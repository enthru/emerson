// Vertiv / Emerson R48-2000R rectifier control over CAN (MCP2515) with a web UI.
// Target: ESP32-DevKitC V4 (ESP32-WROOM-32), Arduino-ESP32 core 3.x.
//
// Libraries:
//   mcp_can (coryjfowler), Async TCP + ESP Async WebServer (ESP32Async).
//
// Design rule: only loop() touches the MCP2515. Web handlers run in the
// AsyncTCP task (another core) — they only enqueue a command. Calling
// sendMsgBuf() from there races with loop()'s SPI traffic and can corrupt or
// drop the frame (this is how "permanent voltage not saved" happened).

#include <SPI.h>
#include <mcp_can.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <Update.h>
#include <ArduinoOTA.h>

// --- WiFi ---
// Credentials live in NVS (set through the portal). The setup AP comes up when
// none are saved, when joining fails, or when BOOT (GPIO0) is held at reset.
// The control UI works in AP mode too; settings are at /wifi.
const char* AP_SSID = "Vertiv-Setup";
const char* AP_PASSWORD = "password123";  // >= 8 chars, or "" for an open AP
const unsigned long WIFI_CONNECT_TIMEOUT = 20000;
const int PORTAL_BUTTON_PIN = 0;  // BOOT button
const byte DNS_PORT = 53;

// --- OTA ---
// Browser: http://<ip>/update (user "admin"). Arduino IDE / arduino-cli:
// network port "vertiv-can" at <ip>:3232. Same password for both.
const char* OTA_HOSTNAME = "vertiv-can";
const char* OTA_USER = "admin";
const char* OTA_PASSWORD = "1234";  // Arduino IDE default

Preferences prefs;      // "wifi": network credentials
Preferences settings;   // "settings": rectifier defaults kept by the ESP32
DNSServer dnsServer;
bool portalMode = false;
volatile bool restartRequested = false;
unsigned long restartRequestTime = 0;

// --- Pinout: ESP32-DevKitC V4, VSPI ---
// MCP2515 | ESP32 GPIO
// --------|-----------
// SCK     | 18
// MISO    | 19
// MOSI    | 23
// CS      | 5
// INT     | 4
// VCC     | 5V (TJA1050 transceiver needs 5V). Most MCP2515 boards then drive
//           MISO/INT at 5V — use a level shifter or a 3.3V-capable module.
const int SPI_SCK_PIN = 18;
const int SPI_MISO_PIN = 19;
const int SPI_MOSI_PIN = 23;
const int SPI_CS_PIN = 5;
const int CAN_INT_PIN = 4;

// Crystal on the MCP2515 module: most blue boards have 8 MHz, some 16 MHz.
#define MCP_CRYSTAL MCP_8MHZ

MCP_CAN CAN0(SPI_CS_PIN);
AsyncWebServer server(80);

// --- CAN protocol ---
const uint32_t VERTIV_COMMAND_ID = 0x06080783;
const uint32_t VERTIV_READ_REQUEST_ID = 0x06000783;
// mcp_can sets bit 31 on extended IDs; mask it off before comparing.
const uint32_t VERTIV_RESPONSE_ID = 0x060F8003;
const uint32_t CAN_EXT_ID_MASK = 0x1FFFFFFF;

enum MeasurementType : uint8_t {
  OUTPUT_VOLTAGE = 0x01,
  OUTPUT_CURRENT = 0x02,
  OUTPUT_CURRENT_LIMIT = 0x03,
  TEMPERATURE = 0x04,
  SUPPLY_VOLTAGE = 0x05,
};

enum CommandReg : uint8_t {
  // 0x19 (permanent current limit on e3 models) is rejected by the R48-2000R
  // with code 0xF2, so the "permanent" limit is kept in ESP32 NVS instead and
  // applied through the online register — see applyPermCurrentLimit().
  REG_ONLINE_VOLTAGE = 0x21,
  REG_ONLINE_CURRENT_LIMIT = 0x22,
  REG_PERMANENT_VOLTAGE = 0x24,
  REG_WALK_IN_TIME = 0x29,
  REG_WALK_IN = 0x32,
  REG_FAN_SPEED = 0x33,
};

// Accepted ranges (rectifier silently ignores out-of-range values).
const float VOLTAGE_MIN = 41.0f;
const float VOLTAGE_MAX = 58.5f;
const float CURRENT_LIMIT_MIN = 0.10f;
const float CURRENT_LIMIT_MAX = 1.21f;

// --- Measurements (written by loop, read by the web task) ---
volatile float outputVoltage = 0.0f;
volatile float outputCurrent = 0.0f;
volatile float outputCurrentLimit = 0.0f;
volatile float temperature = 0.0f;
volatile float supplyVoltage = 0.0f;

// --- Pending command delay ---
volatile bool isCommandPending = false;
volatile unsigned long commandSentTime = 0;
const unsigned long PERMANENT_COMMAND_DELAY = 45000;

// --- Command queue: web task -> loop() ---
struct CanCommand {
  uint8_t reg;
  uint8_t payload[4];
  bool waitAfter;  // pause polling after sending (permanent/non-volatile settings)
};
QueueHandle_t commandQueue;

// Settings the rectifier cannot keep itself, held in ESP32 NVS and pushed
// through the online registers: the current limit (no permanent register on
// the R48-2000R) and voltages below 48 V (the lowest it stores). "target" is
// what gets pushed: the NVS value, or a manual online setting until reboot.
// <= 0: nothing enforced.
const float RECTIFIER_MIN_STORED_VOLTAGE = 48.0f;
const unsigned long REAPPLY_INTERVAL = 30000;
volatile float targetCurrentLimit = 0.0f;
volatile float permCurrentLimit = 0.0f;
volatile float targetVoltage = 0.0f;
volatile float permVoltage = 0.0f;
unsigned long lastReapplyTime = 0;

// Outcome of the last set command, shown in the web UI.
volatile uint8_t lastCmdReg = 0;
char lastCmdResult[64] = "";

const char* html_page = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Vertiv R48-2000R</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
:root {
  color-scheme: light;
  --bg: #f3f4f6; --surface: #ffffff; --border: #e2e4e8;
  --text: #191919; --text-2: #666666; --accent: #257de0; --accent-hover: #1b66bb;
  --series-1: #257de0; --series-2: #f47230; --grid: #eceef1;
  --ok: #008a17; --warn: #b26b00; --bad: #d03b3c; --input: #ffffff;
}
@media (prefers-color-scheme: dark) {
  :root {
    color-scheme: dark;
    --bg: #111214; --surface: #191919; --border: #2c2d30;
    --text: #efefef; --text-2: #9c9c9c; --accent: #338ced; --accent-hover: #5aa3f2;
    --series-1: #338ced; --series-2: #e76624; --grid: #26272a;
    --ok: #0aac23; --warn: #d28e05; --bad: #eb6263; --input: #121314;
  }
}
* { box-sizing: border-box; }
body { margin: 0; font: 14px/1.45 system-ui, -apple-system, "Segoe UI", Roboto, sans-serif; background: var(--bg); color: var(--text); }
header { display: flex; align-items: center; gap: 16px; padding: 14px 28px; background: var(--surface); border-bottom: 1px solid var(--border); flex-wrap: wrap; }
header h1 { font-size: 18px; margin: 0; font-weight: 600; }
header .sub { color: var(--text-2); }
header nav { margin-left: auto; display: flex; gap: 18px; }
a { color: var(--accent); text-decoration: none; }
a:hover { text-decoration: underline; }
.pill { display: inline-flex; align-items: center; gap: 6px; padding: 3px 10px; border-radius: 999px; border: 1px solid var(--border); font-size: 12px; color: var(--text-2); }
.dot { width: 8px; height: 8px; border-radius: 50%; background: var(--text-2); }
.pill.ok .dot { background: var(--ok); } .pill.bad .dot { background: var(--bad); }
main { max-width: 1400px; margin: 0 auto; padding: 24px 28px 40px; display: grid; gap: 20px; }
.tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 14px; }
.tile, .card { background: var(--surface); border: 1px solid var(--border); border-radius: 10px; }
.tile { padding: 14px 16px; }
.tile .label { color: var(--text-2); font-size: 12px; text-transform: uppercase; letter-spacing: .04em; }
.tile .value { font-size: 28px; font-weight: 600; font-variant-numeric: tabular-nums; margin-top: 4px; }
.tile .value small { font-size: 15px; font-weight: 500; color: var(--text-2); margin-left: 3px; }
.tile .note { color: var(--text-2); font-size: 12px; margin-top: 2px; min-height: 17px; }
.grid3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 20px; }
.grid2 { display: grid; grid-template-columns: repeat(2, 1fr); gap: 20px; }
@media (max-width: 1100px) { .grid3 { grid-template-columns: 1fr 1fr; } }
@media (max-width: 760px) { .grid3, .grid2 { grid-template-columns: 1fr; } header { padding: 12px 16px; } main { padding: 16px; } }
.card { padding: 18px 20px; }
.card h2 { font-size: 15px; margin: 0 0 4px; font-weight: 600; }
.card .hint { color: var(--text-2); font-size: 12.5px; margin: 0 0 14px; }
.field { margin-bottom: 14px; }
.field > span { display: block; font-size: 12.5px; color: var(--text-2); margin-bottom: 5px; }
.row { display: flex; gap: 8px; }
input[type=number] { flex: 1; min-width: 0; padding: 8px 10px; border: 1px solid var(--border); border-radius: 6px; background: var(--input); color: var(--text); font: inherit; font-variant-numeric: tabular-nums; }
input[type=number]:focus { outline: 2px solid var(--accent); outline-offset: -1px; }
button { padding: 8px 14px; border: 0; border-radius: 6px; background: var(--accent); color: #fff; font: inherit; font-weight: 500; cursor: pointer; white-space: nowrap; }
button:hover:not(:disabled) { background: var(--accent-hover); }
button.secondary { background: transparent; color: var(--text); border: 1px solid var(--border); }
button.secondary:hover:not(:disabled) { background: var(--bg); }
button:disabled { opacity: .45; cursor: not-allowed; }
.seg { display: flex; gap: 8px; }
.seg button { flex: 1; }
.kv { display: flex; justify-content: space-between; padding: 7px 0; border-top: 1px solid var(--border); font-size: 13px; }
.kv b { font-weight: 600; font-variant-numeric: tabular-nums; }
.banner { display: none; padding: 10px 14px; border-radius: 8px; border: 1px solid var(--warn); color: var(--warn); background: var(--surface); font-weight: 500; }
.chart-head { display: flex; justify-content: space-between; align-items: baseline; }
.chart-head .now { color: var(--text-2); font-size: 12.5px; }
.chart { position: relative; height: 200px; margin-top: 8px; }
.chart svg { width: 100%; height: 100%; display: block; overflow: visible; }
.chart .axis { fill: var(--text-2); font-size: 11px; font-variant-numeric: tabular-nums; }
.chart .gridline { stroke: var(--grid); stroke-width: 1; }
.chart .line { fill: none; stroke-width: 2; stroke-linejoin: round; stroke-linecap: round; }
.chart .cross { stroke: var(--text-2); stroke-width: 1; stroke-dasharray: 3 3; }
.chart .tip { position: absolute; pointer-events: none; background: var(--surface); border: 1px solid var(--border); border-radius: 6px; padding: 4px 8px; font-size: 12px; white-space: nowrap; display: none; box-shadow: 0 2px 8px rgba(0,0,0,.12); }
.empty { color: var(--text-2); font-size: 12.5px; position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; }
details summary { cursor: pointer; color: var(--text-2); font-size: 12.5px; margin-top: 8px; }
table { width: 100%; border-collapse: collapse; font-size: 12.5px; font-variant-numeric: tabular-nums; margin-top: 6px; }
th, td { text-align: right; padding: 4px 8px; border-bottom: 1px solid var(--border); }
th:first-child, td:first-child { text-align: left; }
th { color: var(--text-2); font-weight: 500; }
.log { max-height: 220px; overflow: auto; font-size: 13px; }
.log div { padding: 6px 0; border-top: 1px solid var(--border); display: flex; gap: 12px; }
.log time { color: var(--text-2); font-variant-numeric: tabular-nums; flex: none; }
.log .err { color: var(--bad); }
#toast { position: fixed; right: 20px; bottom: 20px; max-width: 380px; background: var(--surface); border: 1px solid var(--border); border-left: 4px solid var(--accent); border-radius: 8px; padding: 12px 14px; box-shadow: 0 6px 24px rgba(0,0,0,.18); display: none; }
#toast.err { border-left-color: var(--bad); }
</style>
</head>
<body>
<header>
  <h1>Vertiv R48-2000R</h1>
  <span class="sub">CAN rectifier control</span>
  <span id="link" class="pill"><span class="dot"></span><span id="linkText">connecting</span></span>
  <nav><a href="/wifi">WiFi</a><a href="/update">Firmware update</a></nav>
</header>

<main>
  <div id="pending" class="banner"></div>

  <section class="tiles">
    <div class="tile"><div class="label">Output voltage</div><div class="value"><span id="tV">--</span><small>V</small></div><div class="note" id="tVnote"></div></div>
    <div class="tile"><div class="label">Output current</div><div class="value"><span id="tI">--</span><small>A</small></div><div class="note"></div></div>
    <div class="tile"><div class="label">Output power</div><div class="value"><span id="tP">--</span><small>W</small></div><div class="note"></div></div>
    <div class="tile"><div class="label">Current limit</div><div class="value"><span id="tL">--</span><small>%</small></div><div class="note" id="tLnote"></div></div>
    <div class="tile"><div class="label">Temperature</div><div class="value"><span id="tT">--</span><small>&deg;C</small></div><div class="note"></div></div>
    <div class="tile"><div class="label">AC input</div><div class="value"><span id="tA">--</span><small>V</small></div><div class="note"></div></div>
  </section>

  <section class="grid3">
    <div class="card">
      <h2>Output voltage</h2>
      <p class="hint">41.0 &ndash; 58.5 V. Permanent values from 48 V are stored in the rectifier; lower ones are kept by the ESP32 and re-sent every 30 s.</p>
      <form class="field" data-url="/set_online_v"><span>Online (until ESP32 reboot)</span>
        <div class="row"><input type="number" name="value" step="0.1" min="41" max="58.5" placeholder="e.g. 53.5" required><button class="cmd">Apply</button></div></form>
      <form class="field" data-url="/set_perm_v"><span>Permanent</span>
        <div class="row"><input type="number" name="value" step="0.1" min="41" max="58.5" placeholder="e.g. 48.0" required><button class="cmd">Save</button></div></form>
      <div class="kv"><span>Kept by ESP32</span><b id="permV">--</b></div>
    </div>

    <div class="card">
      <h2>Current limit</h2>
      <p class="hint">10 &ndash; 121 %. This model has no permanent limit register: the permanent value is kept by the ESP32 and re-sent every 30 s.</p>
      <form class="field" data-url="/set_online_c" data-scale="0.01"><span>Online (until ESP32 reboot)</span>
        <div class="row"><input type="number" name="value" step="1" min="10" max="121" placeholder="%" required><button class="cmd">Apply</button></div></form>
      <form class="field" data-url="/set_perm_c" data-scale="0.01"><span>Permanent</span>
        <div class="row"><input type="number" name="value" step="1" min="10" max="121" placeholder="%" required><button class="cmd">Save</button></div></form>
      <div class="kv"><span>Kept by ESP32</span><b id="permC">--</b></div>
    </div>

    <div class="card">
      <h2>Fan &amp; walk-in</h2>
      <p class="hint">These are stored in the rectifier; it needs about 45 s to apply them.</p>
      <form class="field" data-url="/set_fan_speed" data-param="speed"><span>Fan</span>
        <div class="seg"><button class="cmd secondary" value="auto">Auto</button><button class="cmd secondary" value="full">Full speed</button></div></form>
      <form class="field" data-url="/set_walk_in" data-param="state"><span>Walk-in (soft start)</span>
        <div class="seg"><button class="cmd secondary" value="on">On</button><button class="cmd secondary" value="off">Off</button></div></form>
      <form class="field" data-url="/set_walk_in_time"><span>Walk-in time, s</span>
        <div class="row"><input type="number" name="value" step="1" min="0" placeholder="e.g. 10" required><button class="cmd">Set</button></div></form>
    </div>
  </section>

  <section class="grid2">
    <div class="card">
      <div class="chart-head"><h2>Output voltage, V</h2><span class="now">last 15 min</span></div>
      <div class="chart" id="chV"></div>
    </div>
    <div class="card">
      <div class="chart-head"><h2>Output current, A</h2><span class="now">last 15 min</span></div>
      <div class="chart" id="chI"></div>
    </div>
  </section>

  <section class="grid2">
    <div class="card">
      <h2>Activity</h2>
      <div class="kv"><span>Last command</span><b id="lastCmd">--</b></div>
      <div class="log" id="log"></div>
    </div>
    <div class="card">
      <h2>Readings</h2>
      <details><summary>Show recent readings as a table</summary>
        <table><thead><tr><th>Time</th><th>Voltage, V</th><th>Current, A</th><th>Limit, %</th><th>Temp, &deg;C</th><th>AC, V</th></tr></thead><tbody id="tbl"></tbody></table>
      </details>
    </div>
  </section>
</main>
<div id="toast"></div>

<script>
const $ = id => document.getElementById(id);
const hist = [];               // {t, v, i, l, temp, ac}
const HIST_MS = 15 * 60 * 1000;
let lastOk = 0, lastSig = '';

const fmtTime = t => new Date(t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });

function toast(text, err) {
  const el = $('toast');
  el.textContent = text; el.className = err ? 'err' : ''; el.style.display = 'block';
  clearTimeout(toast.h); toast.h = setTimeout(() => el.style.display = 'none', 6000);
  const row = document.createElement('div');
  row.innerHTML = '<time></time><span></span>';
  row.firstChild.textContent = fmtTime(Date.now());
  row.lastChild.textContent = text;
  if (err) row.lastChild.className = 'err';
  $('log').prepend(row);
}

function niceTicks(min, max, n) {
  const span = max - min || 1, step0 = span / n, mag = Math.pow(10, Math.floor(Math.log10(step0)));
  const step = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => s >= step0);
  const lo = Math.floor(min / step) * step, hi = Math.ceil(max / step) * step, out = [];
  for (let x = lo; x <= hi + step / 2; x += step) out.push(+x.toFixed(6));
  return out;
}

function drawChart(el, key, color, unit, digits) {
  const pts = hist.filter(p => p[key] != null);
  const W = el.clientWidth, H = el.clientHeight, L = 44, R = 8, T = 8, B = 22;
  if (pts.length < 2) { el.innerHTML = '<div class="empty">Collecting data&hellip;</div>'; return; }
  const t1 = pts[pts.length - 1].t, t0 = Math.min(pts[0].t, t1 - 60000);
  let lo = Math.min(...pts.map(p => p[key])), hi = Math.max(...pts.map(p => p[key]));
  const pad = Math.max((hi - lo) * 0.15, key === 'v' ? 0.2 : 0.5);
  lo -= pad; hi += pad;
  if (key === 'i' && lo < 0) lo = 0;
  const ticks = niceTicks(lo, hi, 4); lo = ticks[0]; hi = ticks[ticks.length - 1];
  const x = t => L + (t - t0) / (t1 - t0) * (W - L - R), y = v => T + (hi - v) / (hi - lo) * (H - T - B);
  let s = `<svg viewBox="0 0 ${W} ${H}">`;
  ticks.forEach(v => s += `<line class="gridline" x1="${L}" x2="${W - R}" y1="${y(v)}" y2="${y(v)}"/><text class="axis" x="${L - 6}" y="${y(v) + 4}" text-anchor="end">${v}</text>`);
  [t0, (t0 + t1) / 2, t1].forEach((t, k) => s += `<text class="axis" x="${x(t)}" y="${H - 4}" text-anchor="${['start', 'middle', 'end'][k]}">${t1 - t0 > 180000 ? fmtTime(t).slice(0, 5) : fmtTime(t)}</text>`);
  s += `<path class="line" stroke="${color}" d="${pts.map((p, k) => (k ? 'L' : 'M') + x(p.t).toFixed(1) + ' ' + y(p[key]).toFixed(1)).join('')}"/>`;
  s += `<line class="cross" y1="${T}" y2="${H - B}" style="display:none"/><circle r="4" fill="${color}" stroke="var(--surface)" stroke-width="2" style="display:none"/>`;
  s += `<rect x="${L}" y="0" width="${W - L - R}" height="${H}" fill="transparent"/></svg><div class="tip"></div>`;
  el.innerHTML = s;
  const svg = el.querySelector('svg'), cross = svg.querySelector('.cross'), dot = svg.querySelector('circle'), tip = el.querySelector('.tip');
  svg.addEventListener('mousemove', e => {
    const mx = e.offsetX, tt = t0 + (mx - L) / (W - L - R) * (t1 - t0);
    let best = pts[0]; pts.forEach(p => { if (Math.abs(p.t - tt) < Math.abs(best.t - tt)) best = p; });
    const px = x(best.t), py = y(best[key]);
    cross.setAttribute('x1', px); cross.setAttribute('x2', px); cross.style.display = '';
    dot.setAttribute('cx', px); dot.setAttribute('cy', py); dot.style.display = '';
    tip.textContent = fmtTime(best.t) + '  ' + best[key].toFixed(digits) + ' ' + unit;
    tip.style.display = 'block';
    tip.style.left = Math.min(px + 10, W - tip.offsetWidth) + 'px'; tip.style.top = Math.max(py - 34, 0) + 'px';
  });
  svg.addEventListener('mouseleave', () => { cross.style.display = dot.style.display = 'none'; tip.style.display = 'none'; });
}

function redraw() {
  const css = getComputedStyle(document.documentElement);
  drawChart($('chV'), 'v', css.getPropertyValue('--series-1').trim(), 'V', 2);
  drawChart($('chI'), 'i', css.getPropertyValue('--series-2').trim(), 'A', 2);
  $('tbl').innerHTML = hist.slice(-20).reverse().map(p =>
    `<tr><td>${fmtTime(p.t)}</td><td>${p.v.toFixed(2)}</td><td>${p.i.toFixed(2)}</td><td>${(p.l * 100).toFixed(1)}</td><td>${p.temp.toFixed(1)}</td><td>${p.ac.toFixed(0)}</td></tr>`).join('');
}

function update() {
  fetch('/data').then(r => r.json()).then(d => {
    lastOk = Date.now();
    $('tV').textContent = d.outputVoltage.toFixed(2);
    $('tI').textContent = d.outputCurrent.toFixed(2);
    $('tP').textContent = Math.round(d.outputVoltage * d.outputCurrent);
    $('tL').textContent = (d.outputCurrentLimit * 100).toFixed(1);
    $('tT').textContent = d.temperature.toFixed(1);
    $('tA').textContent = d.supplyVoltage.toFixed(0);
    $('permV').textContent = d.permVoltage > 0 ? d.permVoltage.toFixed(2) + ' V' : 'not set (rectifier keeps its own)';
    $('permC').textContent = d.permCurrentLimit > 0 ? (d.permCurrentLimit * 100).toFixed(1) + ' %' : 'not set';
    $('tVnote').textContent = d.permVoltage > 0 ? 'held at ' + d.permVoltage.toFixed(1) + ' V by ESP32' : '';
    $('tLnote').textContent = d.permCurrentLimit > 0 ? 'held at ' + (d.permCurrentLimit * 100).toFixed(0) + ' % by ESP32' : '';
    $('lastCmd').textContent = d.lastCommand || '--';
    document.querySelectorAll('.cmd').forEach(b => b.disabled = d.isCommandPending);
    const pend = $('pending');
    pend.style.display = d.isCommandPending ? 'block' : 'none';
    if (d.isCommandPending) pend.textContent = 'Rectifier is applying a stored setting: controls unlock in ' + d.remainingTime + ' s.';

    const sig = [d.outputVoltage, d.outputCurrent, d.outputCurrentLimit, d.temperature, d.supplyVoltage].join();
    const now = Date.now();
    if (sig !== lastSig || !hist.length || now - hist[hist.length - 1].t > 10000) {
      lastSig = sig;
      hist.push({ t: now, v: d.outputVoltage, i: d.outputCurrent, l: d.outputCurrentLimit, temp: d.temperature, ac: d.supplyVoltage });
      while (hist.length && now - hist[0].t > HIST_MS) hist.shift();
      redraw();
    }
  }).catch(() => {}).finally(() => {
    const ok = Date.now() - lastOk < 5000;
    $('link').className = 'pill ' + (ok ? 'ok' : 'bad');
    $('linkText').textContent = ok ? 'online' : 'no connection';
  });
}

document.querySelectorAll('form[data-url]').forEach(form => {
  form.addEventListener('submit', e => {
    e.preventDefault();
    let body;
    if (form.dataset.param) {
      body = form.dataset.param + '=' + encodeURIComponent(e.submitter.value);
    } else {
      let v = parseFloat(form.elements.value.value);
      if (form.dataset.scale) v = +(v * parseFloat(form.dataset.scale)).toFixed(4);
      body = 'value=' + encodeURIComponent(v);
    }
    fetch(form.dataset.url, { method: 'POST', body, headers: { 'Content-Type': 'application/x-www-form-urlencoded' } })
      .then(r => r.text().then(t => toast(t, !r.ok)))
      .catch(() => toast('Request failed: no connection to the ESP32.', true))
      .finally(update);
  });
});

window.addEventListener('resize', redraw);
setInterval(update, 2000);
update();
</script>
</body>
</html>
)rawliteral";

// --- Byte helpers: Vertiv sends IEEE-754 floats big-endian ---
void floatToBytesBE(float f, uint8_t out[4]) {
  uint32_t u;
  memcpy(&u, &f, 4);
  out[0] = u >> 24;
  out[1] = u >> 16;
  out[2] = u >> 8;
  out[3] = u;
}

float bytesToFloatBE(const uint8_t b[4]) {
  uint32_t u = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
  float f;
  memcpy(&f, &u, 4);
  return f;
}

// --- Called from the web task: only enqueue ---
bool enqueueFloat(uint8_t reg, float value, bool waitAfter) {
  CanCommand cmd;
  cmd.reg = reg;
  floatToBytesBE(value, cmd.payload);
  cmd.waitAfter = waitAfter;
  return xQueueSend(commandQueue, &cmd, 0) == pdTRUE;
}

bool enqueueFlag(uint8_t reg, bool on, bool waitAfter) {
  CanCommand cmd;
  cmd.reg = reg;
  cmd.payload[0] = on ? 0x01 : 0x00;
  cmd.payload[1] = cmd.payload[2] = cmd.payload[3] = 0x00;
  cmd.waitAfter = waitAfter;
  return xQueueSend(commandQueue, &cmd, 0) == pdTRUE;
}

// --- CAN I/O (loop() only) ---
bool sendFrame(uint32_t id, const uint8_t data[8]) {
  // MCP2515 can be briefly busy (all TX buffers full) — retry a few times.
  for (int attempt = 0; attempt < 3; attempt++) {
    if (CAN0.sendMsgBuf(id, 1, 8, (byte*)data) == CAN_OK) return true;
    delay(5);
  }
  return false;
}

void sendCommand(const CanCommand& cmd) {
  uint8_t data[8] = { 0x03, 0xF0, 0x00, cmd.reg, cmd.payload[0], cmd.payload[1], cmd.payload[2], cmd.payload[3] };
  Serial.printf("TX cmd reg 0x%02X data %02X %02X %02X %02X %02X %02X %02X %02X\n", cmd.reg,
                data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);
  lastCmdReg = cmd.reg;
  if (!sendFrame(VERTIV_COMMAND_ID, data)) {
    Serial.printf("ERROR: command reg 0x%02X not sent (CAN TX failed)\n", cmd.reg);
    snprintf(lastCmdResult, sizeof(lastCmdResult), "reg 0x%02X: CAN TX failed", cmd.reg);
    return;
  }
  snprintf(lastCmdResult, sizeof(lastCmdResult), "reg 0x%02X sent, no reply yet", cmd.reg);
  if (cmd.waitAfter) {
    commandSentTime = millis();
    isCommandPending = true;
  }
}

void readVertivSetting(uint8_t measurementNo) {
  uint8_t data[8] = { 0x01, 0xF0, 0x00, measurementNo, 0x00, 0x00, 0x00, 0x00 };
  if (!sendFrame(VERTIV_READ_REQUEST_ID, data)) {
    Serial.printf("ERROR: read request 0x%02X not sent\n", measurementNo);
  }
}

bool enqueueFloat(uint8_t reg, float value, bool waitAfter);

// The rectifier drops online settings when it restarts (mains loss, CAN
// timeout), so the targets are re-sent periodically. Online writes are
// volatile, repeating them is harmless.
void reapplyTargets() {
  if (targetVoltage > 0) enqueueFloat(REG_ONLINE_VOLTAGE, targetVoltage, false);
  if (targetCurrentLimit > 0) enqueueFloat(REG_ONLINE_CURRENT_LIMIT, targetCurrentLimit, false);
}

void processIncomingCanMessages() {
  // Drain everything the MCP2515 has buffered.
  while (CAN0.checkReceive() == CAN_MSGAVAIL) {
    unsigned long rxId;
    uint8_t len;
    uint8_t rxBuf[8];
    if (CAN0.readMsgBuf(&rxId, &len, rxBuf) != CAN_OK) return;
    uint32_t id = rxId & CAN_EXT_ID_MASK;

    Serial.printf("RX 0x%08lX [%u]", (unsigned long)id, len);
    for (int i = 0; i < len; i++) Serial.printf(" %02X", rxBuf[i]);
    Serial.println();

    if (id != VERTIV_RESPONSE_ID || len != 8) continue;

    uint8_t reg = rxBuf[3];
    float value = bytesToFloatBE(&rxBuf[4]);

    // Bit 7 of byte 0 flags a rejected request; byte 1 then carries an error
    // code (seen: 0xF2 for a register the model does not support).
    if (rxBuf[0] & 0x80) {
      Serial.printf("REJECTED: type 0x%02X reg 0x%02X code 0x%02X\n", rxBuf[0] & 0x7F, reg, rxBuf[1]);
      if ((rxBuf[0] & 0x7F) == 0x43 && reg == lastCmdReg) {
        snprintf(lastCmdResult, sizeof(lastCmdResult), "reg 0x%02X rejected by rectifier (code 0x%02X)", reg, rxBuf[1]);
        isCommandPending = false;  // nothing to wait for
      }
      continue;
    }
    if (rxBuf[1] != 0xF0) continue;

    if (rxBuf[0] == 0x41 && rxBuf[2] == 0x00) {
      switch (reg) {
        case OUTPUT_VOLTAGE: outputVoltage = value; break;
        case OUTPUT_CURRENT: outputCurrent = value; break;
        case OUTPUT_CURRENT_LIMIT: outputCurrentLimit = value; break;
        case TEMPERATURE: temperature = value; break;
        case SUPPLY_VOLTAGE: supplyVoltage = value; break;
        default: Serial.printf("READ reg 0x%02X = %.4f (raw %02X %02X %02X %02X)\n", reg, value,
                               rxBuf[4], rxBuf[5], rxBuf[6], rxBuf[7]);
      }
    } else if (rxBuf[0] == 0x43) {
      Serial.printf("ACK reg 0x%02X\n", reg);
      if (reg == lastCmdReg) snprintf(lastCmdResult, sizeof(lastCmdResult), "reg 0x%02X accepted", reg);
    } else {
      Serial.printf("Reply: type 0x%02X reg 0x%02X\n", rxBuf[0], reg);
    }
  }
}


// --- OTA (browser upload + ArduinoOTA) ---
const char* update_page = R"rawliteral(
<!DOCTYPE html><html><head><title>Firmware update</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>body{font-family:sans-serif;margin:20px;background:#f0f0f0}
.c{max-width:420px;margin:auto;padding:20px;background:#fff;border-radius:8px}
input,button{width:100%;padding:10px;margin-bottom:10px;box-sizing:border-box}
button{background:#007BFF;color:#fff;border:none;border-radius:4px}</style></head>
<body><div class="c"><h2>Firmware update</h2>
<p>Pick <b>emerson.ino.bin</b> (Sketch &rarr; Export Compiled Binary), not the merged one.</p>
<input type="file" id="f" accept=".bin"><button id="b">Upload</button>
<p id="s"></p><p><a href="/">Back to control</a></p></div>
<script>
document.getElementById('b').onclick = () => {
  const f = document.getElementById('f').files[0];
  const s = document.getElementById('s');
  if (!f) { s.innerText = 'Choose a file first.'; return; }
  const fd = new FormData(); fd.append('firmware', f, f.name);
  const x = new XMLHttpRequest();
  x.upload.onprogress = e => { if (e.lengthComputable) s.innerText = 'Uploading ' + Math.round(e.loaded * 100 / e.total) + '%'; };
  x.onload = () => { s.innerText = x.responseText; };
  x.onerror = () => { s.innerText = 'Upload failed.'; };
  x.open('POST', '/update'); x.send(fd);
};
</script></body></html>
)rawliteral";

String otaError;
void requestRestart();

void setupOtaRoutes() {
  server.on("/update", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (!request->authenticate(OTA_USER, OTA_PASSWORD)) return request->requestAuthentication();
    request->send(200, "text/html", update_page);
  });

  server.on(
    "/update", HTTP_POST,
    [](AsyncWebServerRequest* request) {
      if (!request->authenticate(OTA_USER, OTA_PASSWORD)) return request->requestAuthentication();
      bool ok = otaError.length() == 0 && !Update.hasError();
      request->send(ok ? 200 : 500, "text/plain", ok ? "Update OK, rebooting..." : "Update failed: " + otaError);
      if (ok) requestRestart();
    },
    [](AsyncWebServerRequest* request, String filename, size_t index, uint8_t* data, size_t len, bool final) {
      if (!request->authenticate(OTA_USER, OTA_PASSWORD)) return;
      if (index == 0) {
        otaError = "";
        Serial.printf("OTA upload: %s\n", filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) otaError = Update.errorString();
      }
      if (otaError.length() == 0 && Update.write(data, len) != len) otaError = Update.errorString();
      if (final && otaError.length() == 0) {
        if (Update.end(true)) {
          Serial.printf("OTA upload done: %u bytes\n", (unsigned)(index + len));
        } else {
          otaError = Update.errorString();
        }
      }
      if (otaError.length() && Update.isRunning()) Update.abort();
    });
}

void setupArduinoOta() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { Serial.println("ArduinoOTA: start"); });
  ArduinoOTA.onEnd([]() { Serial.println("ArduinoOTA: done"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("ArduinoOTA error %u\n", e); });
  ArduinoOTA.begin();
}

// --- WiFi portal ---
String htmlEscape(const String& in) {
  String out;
  for (char c : in) {
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      default: out += c;
    }
  }
  return out;
}

String wifiPage() {
  String savedSsid = prefs.getString("ssid", "");
  String page = F("<!DOCTYPE html><html><head><title>WiFi setup</title>"
                  "<meta name='viewport' content='width=device-width, initial-scale=1'>"
                  "<style>body{font-family:sans-serif;margin:20px;background:#f0f0f0}"
                  ".c{max-width:420px;margin:auto;padding:20px;background:#fff;border-radius:8px}"
                  "input,button{width:100%;padding:10px;margin-bottom:10px;box-sizing:border-box}"
                  "button{background:#007BFF;color:#fff;border:none;border-radius:4px}"
                  "li{cursor:pointer;color:#007BFF;margin:4px 0}</style></head><body><div class='c'>"
                  "<h2>WiFi setup</h2>");
  if (WiFi.status() == WL_CONNECTED) {
    page += "<p>Connected to <b>" + htmlEscape(WiFi.SSID()) + "</b>, IP " + WiFi.localIP().toString() + "</p>";
  } else if (portalMode) {
    page += F("<p>Setup mode: not connected to a network.</p>");
  }

  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_FAILED) WiFi.scanNetworks(true);  // start one for the next reload
  if (n > 0) {
    page += F("<p>Networks (tap to pick):</p><ul>");
    for (int i = 0; i < n && i < 20; i++) {
      String s = htmlEscape(WiFi.SSID(i));
      if (s.length() == 0) continue;
      page += "<li onclick=\"document.getElementById('ssid').value=this.dataset.s\" data-s=\"" + s + "\">" +
              s + " (" + String(WiFi.RSSI(i)) + " dBm)</li>";
    }
    page += F("</ul>");
  } else {
    page += F("<p>Scanning networks... <a href='/wifi'>reload</a></p>");
  }

  page += "<form method='POST' action='/wifi'>"
          "<input id='ssid' name='ssid' placeholder='SSID' required value=\"" + htmlEscape(savedSsid) + "\">"
          "<input name='pass' type='password' placeholder='Password'>"
          "<button type='submit'>Save and reboot</button></form>"
          "<form method='POST' action='/wifi/forget'><button type='submit' style='background:#dc3545'>"
          "Forget network (start setup AP)</button></form>"
          "<p><a href='/'>Back to control</a></p></div></body></html>";
  return page;
}

void requestRestart() {
  restartRequestTime = millis();
  restartRequested = true;
}

void setupWifiRoutes() {
  server.on("/wifi", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(200, "text/html", wifiPage());
  });

  server.on("/wifi", HTTP_POST, [](AsyncWebServerRequest* request) {
    if (!request->hasParam("ssid", true) || request->getParam("ssid", true)->value().length() == 0) {
      request->send(400, "text/plain", "SSID is required.");
      return;
    }
    String newSsid = request->getParam("ssid", true)->value();
    String newPass = request->hasParam("pass", true) ? request->getParam("pass", true)->value() : "";
    prefs.putString("ssid", newSsid);
    prefs.putString("pass", newPass);
    request->send(200, "text/plain", "Saved. Rebooting and connecting to " + newSsid +
                                         ". If it fails, the " + String(AP_SSID) + " access point comes back.");
    requestRestart();
  });

  server.on("/wifi/forget", HTTP_POST, [](AsyncWebServerRequest* request) {
    prefs.remove("ssid");
    prefs.remove("pass");
    request->send(200, "text/plain", "Network forgotten. Rebooting into setup mode (" + String(AP_SSID) + ").");
    requestRestart();
  });

  // Captive portal: in AP mode send every unknown URL (OS connectivity checks
  // included) to the setup page.
  server.onNotFound([](AsyncWebServerRequest* request) {
    if (portalMode) {
      request->redirect("http://" + WiFi.softAPIP().toString() + "/wifi");
    } else {
      request->send(404, "text/plain", "Not found");
    }
  });
}

void startPortal() {
  portalMode = true;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP_STA);  // STA half needed for scanning
  WiFi.softAP(AP_SSID, strlen(AP_PASSWORD) >= 8 ? AP_PASSWORD : nullptr);
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
  WiFi.scanNetworks(true);
  Serial.printf("Setup AP '%s' started, open http://%s/wifi\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

bool connectSavedWifi() {
  String s = prefs.getString("ssid", "");
  if (s.length() == 0) {
    Serial.println("No saved WiFi credentials");
    return false;
  }
  String p = prefs.getString("pass", "");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(s.c_str(), p.c_str());
  Serial.printf("Connecting to '%s'", s.c_str());
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi connect failed");
    return false;
  }
  Serial.print("Connected, IP: ");
  Serial.println(WiFi.localIP());
  return true;
}

// --- Web handlers ---
bool getFloatParam(AsyncWebServerRequest* request, float& out) {
  if (!request->hasParam("value", true)) return false;
  String s = request->getParam("value", true)->value();
  s.trim();
  if (s.length() == 0) return false;
  out = s.toFloat();
  return true;
}

void sendQueued(AsyncWebServerRequest* request, bool ok, const String& what, bool waits) {
  if (!ok) {
    request->send(503, "text/plain", "Command queue full, try again.");
    return;
  }
  String msg = "Command queued: " + what;
  if (waits) msg += ". Please wait " + String(PERMANENT_COMMAND_DELAY / 1000) + " seconds for confirmation.";
  request->send(200, "text/plain", msg);
}

bool rejectIfPending(AsyncWebServerRequest* request) {
  if (isCommandPending) {
    request->send(409, "text/plain", "Previous command still being processed, wait.");
    return true;
  }
  return false;
}

void handleVoltage(AsyncWebServerRequest* request, bool permanent) {
  float v;
  if (!getFloatParam(request, v) || v < VOLTAGE_MIN || v > VOLTAGE_MAX) {
    request->send(400, "text/plain", "Invalid voltage (allowed " + String(VOLTAGE_MIN, 1) + " - " + String(VOLTAGE_MAX, 1) + " V).");
    return;
  }

  if (!permanent) {
    targetVoltage = v;
    sendQueued(request, enqueueFloat(REG_ONLINE_VOLTAGE, v, false),
               "online voltage " + String(v, 2) + " V (until the next ESP32 reboot)", false);
    return;
  }

  if (v >= RECTIFIER_MIN_STORED_VOLTAGE) {
    // The rectifier keeps this itself; stop overriding it from the ESP32.
    if (rejectIfPending(request)) return;
    settings.remove("perm_v");
    permVoltage = 0.0f;
    targetVoltage = 0.0f;
    sendQueued(request, enqueueFloat(REG_PERMANENT_VOLTAGE, v, true),
               "permanent voltage " + String(v, 2) + " V (stored in the rectifier)", true);
    return;
  }

  settings.putFloat("perm_v", v);
  permVoltage = v;
  targetVoltage = v;
  bool ok = enqueueFloat(REG_ONLINE_VOLTAGE, v, false);
  if (!ok) {
    request->send(503, "text/plain", "Command queue full, try again.");
    return;
  }
  request->send(200, "text/plain",
                "Permanent voltage " + String(v, 2) + " V is below the rectifier's 48 V minimum for stored values: "
                "saved in the ESP32, applied at every boot and re-sent every 30 s. Without the ESP32 the rectifier "
                "falls back to its own stored voltage.");
}

void handleCurrent(AsyncWebServerRequest* request, bool permanent) {
  float c;
  if (!getFloatParam(request, c) || c < CURRENT_LIMIT_MIN || c > CURRENT_LIMIT_MAX) {
    request->send(400, "text/plain", "Invalid current limit (allowed 0.10 - 1.21).");
    return;
  }
  if (permanent) {
    settings.putFloat("perm_c", c);
    permCurrentLimit = c;
  }
  targetCurrentLimit = c;
  bool ok = enqueueFloat(REG_ONLINE_CURRENT_LIMIT, c, false);
  if (!ok) {
    request->send(503, "text/plain", "Command queue full, try again.");
    return;
  }
  String msg = String(permanent ? "Permanent" : "Online") + " current limit " + String(c * 100, 1) + "% sent.";
  if (permanent) msg += " Saved in the ESP32: applied at every boot and re-sent every 30 s.";
  else msg += " Until the next ESP32 reboot.";
  request->send(200, "text/plain", msg);
}

void setupRoutes() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(200, "text/html", html_page);
  });

  server.on("/data", HTTP_GET, [](AsyncWebServerRequest* request) {
    long remaining = 0;
    if (isCommandPending) {
      remaining = ((long)PERMANENT_COMMAND_DELAY - (long)(millis() - commandSentTime)) / 1000;
      if (remaining < 0) remaining = 0;
    }
    char json[384];
    snprintf(json, sizeof(json),
             "{\"outputVoltage\":%.2f,\"outputCurrent\":%.2f,\"outputCurrentLimit\":%.3f,"
             "\"temperature\":%.2f,\"supplyVoltage\":%.2f,\"isCommandPending\":%s,\"remainingTime\":%ld,"
             "\"lastCommand\":\"%s\",\"permCurrentLimit\":%.3f,\"permVoltage\":%.2f}",
             outputVoltage, outputCurrent, outputCurrentLimit, temperature, supplyVoltage,
             isCommandPending ? "true" : "false", remaining, lastCmdResult, (float)permCurrentLimit, (float)permVoltage);
    request->send(200, "application/json", json);
  });

  server.on("/set_perm_v", HTTP_POST, [](AsyncWebServerRequest* r) { handleVoltage(r, true); });
  server.on("/set_online_v", HTTP_POST, [](AsyncWebServerRequest* r) { handleVoltage(r, false); });
  server.on("/set_perm_c", HTTP_POST, [](AsyncWebServerRequest* r) { handleCurrent(r, true); });
  server.on("/set_online_c", HTTP_POST, [](AsyncWebServerRequest* r) { handleCurrent(r, false); });

  server.on("/set_fan_speed", HTTP_POST, [](AsyncWebServerRequest* request) {
    if (rejectIfPending(request)) return;
    if (!request->hasParam("speed", true)) {
      request->send(400, "text/plain", "Missing fan speed parameter.");
      return;
    }
    String speed = request->getParam("speed", true)->value();
    // Only auto/full: a fractional speed (float 0.2) is rejected by the
    // R48-2000R with code 0xF2.
    if (speed != "full" && speed != "auto") {
      request->send(400, "text/plain", "Invalid fan speed command.");
      return;
    }
    sendQueued(request, enqueueFlag(REG_FAN_SPEED, speed == "full", true), "fan " + speed, true);
  });

  server.on("/set_walk_in", HTTP_POST, [](AsyncWebServerRequest* request) {
    if (rejectIfPending(request)) return;
    if (!request->hasParam("state", true)) {
      request->send(400, "text/plain", "Missing walk-in state parameter.");
      return;
    }
    String state = request->getParam("state", true)->value();
    if (state != "on" && state != "off") {
      request->send(400, "text/plain", "Invalid walk-in state command.");
      return;
    }
    sendQueued(request, enqueueFlag(REG_WALK_IN, state == "on", true), "walk-in " + state, true);
  });

  server.on("/set_walk_in_time", HTTP_POST, [](AsyncWebServerRequest* request) {
    if (rejectIfPending(request)) return;
    float s;
    if (!getFloatParam(request, s) || s < 0) {
      request->send(400, "text/plain", "Invalid walk-in time value.");
      return;
    }
    sendQueued(request, enqueueFloat(REG_WALK_IN_TIME, s, true), "walk-in time " + String(s, 0) + " s", true);
  });
}

void setup() {
  Serial.begin(115200);
  Serial.println("ESP32 Web Server for Vertiv CAN Control");

  commandQueue = xQueueCreate(8, sizeof(CanCommand));
  pinMode(CAN_INT_PIN, INPUT);
  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, SPI_CS_PIN);

  while (CAN0.begin(MCP_ANY, CAN_125KBPS, MCP_CRYSTAL) != CAN_OK) {
    Serial.println("Error initializing MCP2515, retrying...");
    delay(1000);
  }
  Serial.println("MCP2515 initialized");

  settings.begin("settings", false);
  permCurrentLimit = settings.getFloat("perm_c", 0.0f);
  if (permCurrentLimit >= CURRENT_LIMIT_MIN && permCurrentLimit <= CURRENT_LIMIT_MAX) {
    targetCurrentLimit = permCurrentLimit;
    enqueueFloat(REG_ONLINE_CURRENT_LIMIT, permCurrentLimit, false);
    Serial.printf("Saved permanent current limit %.3f queued\n", (float)permCurrentLimit);
  } else {
    permCurrentLimit = 0.0f;
  }
  permVoltage = settings.getFloat("perm_v", 0.0f);
  if (permVoltage >= VOLTAGE_MIN && permVoltage < RECTIFIER_MIN_STORED_VOLTAGE) {
    targetVoltage = permVoltage;
    enqueueFloat(REG_ONLINE_VOLTAGE, permVoltage, false);
    Serial.printf("Saved permanent voltage %.2f V queued\n", (float)permVoltage);
  } else {
    permVoltage = 0.0f;
  }
  lastReapplyTime = millis();
  CAN0.setMode(MCP_NORMAL);

  prefs.begin("wifi", false);
  pinMode(PORTAL_BUTTON_PIN, INPUT_PULLUP);
  bool forcePortal = digitalRead(PORTAL_BUTTON_PIN) == LOW;
  if (forcePortal) Serial.println("BOOT held: forcing setup portal");
  if (forcePortal || !connectSavedWifi()) startPortal();

  setupRoutes();
  setupWifiRoutes();
  setupOtaRoutes();
  server.begin();
  setupArduinoOta();
}

// Polling state machine
unsigned long lastRequestTime = 0;
int readState = 0;
const unsigned long POLLING_INTERVAL = 5000;
const unsigned long CURRENT_LIMIT_DELAY = 1000;

void loop() {
  if (portalMode) dnsServer.processNextRequest();
  ArduinoOTA.handle();
  if (restartRequested && millis() - restartRequestTime > 1500) ESP.restart();

  processIncomingCanMessages();

  if (!isCommandPending && millis() - lastReapplyTime > REAPPLY_INTERVAL) {
    lastReapplyTime = millis();
    reapplyTargets();
  }

  // Commands go out only from here, and only when nothing is pending.
  CanCommand cmd;
  if (!isCommandPending && xQueueReceive(commandQueue, &cmd, 0) == pdTRUE) {
    sendCommand(cmd);
  }

  if (!isCommandPending) {
    switch (readState) {
      case 0:
        if (millis() - lastRequestTime > POLLING_INTERVAL) {
          readVertivSetting(OUTPUT_VOLTAGE);
          readState = 1;
          lastRequestTime = millis();
        }
        break;
      case 1:
        if (millis() - lastRequestTime > 100) {
          readVertivSetting(OUTPUT_CURRENT);
          readVertivSetting(OUTPUT_CURRENT_LIMIT);
          readState = 2;
          lastRequestTime = millis();
        }
        break;
      case 2:
        if (millis() - lastRequestTime > CURRENT_LIMIT_DELAY) {
          readVertivSetting(TEMPERATURE);
          readVertivSetting(SUPPLY_VOLTAGE);
          readState = 0;
          lastRequestTime = millis();
        }
        break;
    }
  } else if (millis() - commandSentTime > PERMANENT_COMMAND_DELAY) {
    Serial.println("Command delay complete, resuming polling");
    isCommandPending = false;
    readState = 0;
    lastRequestTime = 0;  // poll immediately to show the new value
  }
}
