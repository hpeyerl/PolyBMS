// =============================================================================
// WiFiManager.cpp  - BMW i3 / T-CAN485
//
// Stripped compared to M5Dial version:
//   - No LVGL display push
//   - No Nextion comms
//   - Single-page dark HTML dashboard (auto-refreshes every 2 s)
//
// Routes:
//   GET  /            -> HTML dashboard
//   GET  /api/data    -> JSON pack + per-module data
//   GET  /api/can     -> JSON array of last 50 CAN frames (rolling)
//   GET  /api/settings-> current settings JSON
//   POST /api/settings-> update + save settings
//   POST /api/cantx   -> transmit a raw CAN frame from the browser
//   POST /api/reboot  -> software reboot
//   GET  /update      -> OTA upload form; POST /update -> flash .bin (at rest)
// =============================================================================
#include "WiFiManager.h"
#include "CANManager.h"
#include "GvretServer.h"    // GVRET/SavvyCAN network server
#include "bms_config.h"
#include "board_config.h"   // kNumBuses (per-bus interface config UI)
#include "pool/PackManager.h"
#include "Logger.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Update.h>          // OTA firmware update over the AsyncWebServer
#include <ArduinoOTA.h>      // espota / pio "-t upload" OTA path
#include <ArduinoJson.h>
#include <EEPROM.h>
#include <driver/twai.h>
#if defined(HAS_DISPLAY)
#include "display/Screenshot.h"   // GET /screenshot.bmp (LVGL snapshot)
#endif

extern PackManager bms;
extern EEPROMSettings   settings;
extern CANManager       can;

static AsyncWebServer *server = nullptr;

// OTA upload state (shared between the /update upload + completion handlers).
static bool        s_otaOk    = false;
static const char *s_otaMsg   = nullptr;
static bool        s_otaReady = false;   // ArduinoOTA initialised (STA/AP up)

// True only when the pack is at rest — OTA (flash + reboot) drops cell
// monitoring for a few seconds, so we gate it to when nothing is flowing.
static bool otaSafeNow()
{
    float amps = can.getCanCurrentA();
    if (amps < 0)
        amps = -amps;
    return !can.getChargerActive() && amps < 1.0f;
}

// ---------------------------------------------------------------------------
// CAN frame rolling log (populated by wifiLogCAN, served via /api/can)
// ---------------------------------------------------------------------------
#define CAN_LOG_SIZE 50
struct CANLogEntry {
    uint32_t id;
    uint8_t  data[8];
    uint8_t  len;
    uint8_t  bus;
    uint32_t ts;
};
static CANLogEntry canLog[CAN_LOG_SIZE];
static int canLogHead  = 0;
static int canLogCount = 0;

// GVRET/SavvyCAN server (file-static, like the AsyncWebServer above).
static GvretServer gvret;

void wifiLogCAN(uint8_t bus, uint32_t id, uint8_t *data, uint8_t len)
{
    canLog[canLogHead] = { id, {0}, len, bus, millis() };
    memcpy(canLog[canLogHead].data, data, len < 8 ? len : 8);
    canLogHead = (canLogHead + 1) % CAN_LOG_SIZE;
    if (canLogCount < CAN_LOG_SIZE)
        canLogCount++;
    gvret.pushFrame(bus, id, data, len, false);
}

// ---------------------------------------------------------------------------
// HTML dashboard (single file, auto-refresh)
// ---------------------------------------------------------------------------
static const char INDEX_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PolyBMS</title>
<style>
:root{--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;--bg:#0f172a;--card:#1e293b;--text:#f1f5f9;--sub:#94a3b8;--border:#334155}
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Segoe UI',system-ui,sans-serif;background:var(--bg);color:var(--text);min-height:100vh}
h1{text-align:center;font-size:1.2rem;padding:.8rem;color:var(--ok)}
.tabs{display:flex;border-bottom:2px solid var(--border);padding:0 1rem}
.tab{padding:.5rem 1rem;cursor:pointer;font-size:.82rem;color:var(--sub);border-bottom:2px solid transparent;margin-bottom:-2px}
.tab.active{color:var(--ok);border-bottom-color:var(--ok)}
.panel{display:none;padding:1rem}.panel.active{display:block}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:.5rem;margin-bottom:1rem}
.stat{background:var(--card);border-radius:.5rem;padding:.7rem;text-align:center}
.stat .val{font-size:1.4rem;font-weight:700}.stat .lbl{font-size:.68rem;color:var(--sub);margin-top:.2rem}
.ok{color:var(--ok)}.warn{color:var(--warn)}.err{color:var(--err)}
.modules{display:grid;grid-template-columns:repeat(auto-fill,minmax(340px,1fr));gap:.7rem}
.module{background:var(--card);border-radius:.5rem;padding:.7rem;border:2px solid var(--border)}
.module.faulted{border-color:var(--err)}
.module h3{font-size:.8rem;margin-bottom:.5rem;display:flex;justify-content:space-between}
.src{font-size:.65rem;font-weight:600;padding:1px 5px;margin-left:5px;border-radius:4px;background:#334155;color:#cbd5e1;vertical-align:middle}
.cells{display:grid;grid-template-columns:1fr 1fr;gap:.25rem}
.cell.baln{outline:1px solid #38bdf8;border-radius:4px}
.balbadge{font-size:.6rem;background:#38bdf8;color:#021;padding:1px 5px;border-radius:6px;margin-left:.4rem;vertical-align:middle}
.balctl{margin-top:.4rem}
.bbtn{font-size:.72rem;padding:4px 9px;border:1px solid #38bdf8;background:transparent;color:#38bdf8;border-radius:6px;cursor:pointer}
.bbtn.stop{border-color:#f59e0b;color:#f59e0b}
.bbtn.muted{border-color:#334155;color:#64748b;cursor:default}
.cell{background:#0f172a;border-radius:.25rem;padding:.25rem .4rem;display:flex;align-items:center;gap:.3rem;font-size:.74rem}
.cn{width:1.6rem;color:var(--sub)}.cv{width:3.2rem;font-weight:600}
.bar{flex:1;height:5px;background:var(--border);border-radius:3px;overflow:hidden}
.bf{height:100%;background:var(--ok);transition:width .3s}
.temps{margin-top:.4rem;font-size:.72rem;color:var(--sub)}
#canTable{width:100%;border-collapse:collapse;font-size:.76rem;font-family:monospace}
#canTable th{text-align:left;padding:.3rem .5rem;color:var(--sub);border-bottom:1px solid var(--border)}
#canTable td{padding:.25rem .5rem;border-bottom:1px solid #1e293b}
.sf{background:var(--card);border-radius:.5rem;padding:.7rem;margin-bottom:.8rem}
.sf h4{font-size:.75rem;color:var(--sub);margin-bottom:.4rem;text-transform:uppercase}
.srow{display:flex;gap:.4rem;align-items:flex-end;flex-wrap:wrap}
.srow label{font-size:.72rem;color:var(--sub);display:block;margin-bottom:.2rem}
.srow input{background:#0f172a;border:1px solid var(--border);color:var(--text);padding:.3rem .4rem;border-radius:.25rem;font-family:monospace;font-size:.8rem}
.fi{width:80px}.fd{flex:1;min-width:160px}
button{background:#1d4ed8;color:#fff;border:none;border-radius:.3rem;padding:.35rem .8rem;cursor:pointer;font-size:.8rem}
button:hover{background:#2563eb}
button.red{background:#b91c1c}.button.red:hover{background:#dc2626}
.sgrid{display:grid;grid-template-columns:1fr 1fr;gap:.4rem 1rem}
@media(max-width:480px){.sgrid{grid-template-columns:1fr}}
.sfield{display:flex;flex-direction:column;gap:.15rem}
.sfield label{font-size:.7rem;color:var(--sub)}
.sfield input{background:#0f172a;border:1px solid var(--border);color:var(--text);padding:.28rem .4rem;border-radius:.25rem;font-size:.8rem}
</style>
</head>
<body>
<h1>&#9889; PolyBMS</h1>
<div class="tabs">
  <div class="tab active" onclick="show('pack',this)">Pack</div>
  <div class="tab" onclick="show('can',this)">CAN</div>
  <div class="tab" onclick="show('settings',this)">Settings</div>
  <div class="tab" onclick="show('log',this)">Log</div>
</div>

<div id="pack" class="panel active">
  <div class="grid" id="stats"></div>
  <div class="modules" id="modules"></div>
</div>

<div id="can" class="panel">
  <div class="sf">
    <h4>Send CAN Frame</h4>
    <div class="srow">
      <div><label>ID (hex)</label><input class="fi" id="txid" placeholder="0x351"></div>
      <div class="fd"><label>Data (hex bytes, space-sep)</label><input id="txdata" placeholder="00 01 02 03 04 05 06 07"></div>
      <button onclick="sendCAN()">TX</button>
    </div>
    <div id="txresult" style="font-size:.72rem;margin-top:.3rem;color:var(--sub)"></div>
  </div>
  <table id="canTable">
    <thead><tr><th>ms</th><th>Bus</th><th>ID</th><th>Len</th><th>Data</th></tr></thead>
    <tbody id="canBody"></tbody>
  </table>
</div>

<div id="settings" class="panel">
  <div class="sf">
    <h4>Pack Topology</h4>
    <div class="sgrid">
      <div class="sfield"><label>Modules in Series (V-limit scaling)</label><input id="numSeries" type="number"></div>
      <div class="sfield"><label>Strings in Parallel</label><input id="numParallel" type="number"></div>
      <div class="sfield"><label>SoC 0% V/module</label><input id="socLo" type="number" step="0.1"></div>
      <div class="sfield"><label>SoC 100% V/module</label><input id="socHi" type="number" step="0.1"></div>
    </div>
  </div>
  <div class="sf">
    <h4>Thresholds</h4>
    <div class="sgrid">
      <div class="sfield"><label>OV limit (V/cell)</label><input id="ovSetpoint" type="number" step="0.01"></div>
      <div class="sfield"><label>UV limit (V/cell)</label><input id="uvSetpoint" type="number" step="0.01"></div>
      <div class="sfield"><label>Over-temp (C)</label><input id="otSetpoint" type="number" step="0.5"></div>
      <div class="sfield"><label>Under-temp (C)</label><input id="utSetpoint" type="number" step="0.5"></div>
    </div>
  </div>
  <div class="sf">
    <h4>Connectivity</h4>
    <div class="sgrid">
      <div class="sfield"><label>Battery ID (CAN node)</label><input id="batteryID" type="number"></div>
      <div class="sfield"><label>Log Level (0=debug 4=off)</label><input id="logLevel" type="number"></div>
      <div class="sfield"><label>Charger CAN ID (hex)</label><input id="chargerHeartbeatID"></div>
      <div class="sfield"><label>CAN Inhibit (0/1)</label><input id="canInhibitEnabled" type="number"></div>
    </div>
  </div>
  <div class="sf">
    <h4>WiFi</h4>
    <div class="sgrid">
      <div class="sfield"><label>Mode</label><select id="wifiMode"><option value="0">AP (hotspot)</option><option value="1">STA (join network)</option></select></div>
      <div class="sfield"><label>SSID</label><input id="wifiSSID" maxlength="31"></div>
      <div class="sfield"><label>Password (blank = keep current)</label><input id="wifiPass" type="password" maxlength="31" autocomplete="new-password"></div>
    </div>
    <div style="font-size:.7rem;color:var(--sub);margin-top:.3rem">Applies after Reboot. If STA can't join in 10s it falls back to AP.</div>
  </div>
  <div class="sf">
    <h4>Interfaces</h4>
    <div id="busrows" class="sgrid"></div>
    <div class="sfield" style="margin-top:.5rem"><label>Vehicle bus (SimpBMS/charger TX)</label><select id="vehicleBus"></select></div>
  </div>
  <div style="display:flex;gap:.5rem;margin-top:.5rem">
    <button onclick="saveSettings()">Save Settings</button>
    <button class="red" onclick="reboot()">Reboot</button>
  </div>
  <div id="saveresult" style="font-size:.72rem;margin-top:.4rem;color:var(--sub)"></div>
</div>

<div id="log" class="panel">
  <pre id="logpre" style="font-size:.7rem;line-height:1.3;white-space:pre-wrap;word-break:break-all;max-height:72vh;overflow:auto;padding:1rem;margin:0;color:var(--sub)"></pre>
</div>

<script>
function show(id,el){
  document.querySelectorAll('.panel').forEach(p=>p.classList.remove('active'));
  document.querySelectorAll('.tab').forEach(t=>t.classList.remove('active'));
  document.getElementById(id).classList.add('active');
  el.classList.add('active');
}

function vc(v){
  if(v>=4.1)  return 'ok';
  if(v>=3.3)  return 'ok';
  if(v>=3.0)  return 'warn';
  return 'err';
}
function barPct(v){
  let p=((v-2.8)/(4.2-2.8))*100;
  return Math.min(100,Math.max(0,p));
}

async function fetchData(){
  try{
    const r=await fetch('/api/data'); const d=await r.json();
    const s=document.getElementById('stats');
    const fault=d.faulted;
    s.innerHTML=`
      <div class="stat"><div class="val ${fault?'err':'ok'}">${fault?'FAULT':'OK'}</div><div class="lbl">Status</div></div>
      <div class="stat"><div class="val ok">${d.packV.toFixed(2)}V</div><div class="lbl">Pack Voltage</div></div>
      <div class="stat"><div class="val">${d.soc.toFixed(0)}%</div><div class="lbl">SoC</div></div>
      <div class="stat"><div class="val ${vc(d.lowCell)}">${d.lowCell.toFixed(3)}V</div><div class="lbl">Low Cell</div></div>
      <div class="stat"><div class="val">${d.highCell.toFixed(3)}V</div><div class="lbl">High Cell</div></div>
      <div class="stat"><div class="val">${((d.highCell-d.lowCell)*1000).toFixed(0)}mV</div><div class="lbl">Delta</div></div>
      <div class="stat"><div class="val">${d.avgTemp.toFixed(1)}C</div><div class="lbl">Avg Temp</div></div>
      <div class="stat"><div class="val">${d.numModules}</div><div class="lbl">Modules</div></div>
    `;
    const m=document.getElementById('modules');
    m.innerHTML='';
    (d.modules||[]).forEach(mod=>{
      let cells='';
      const bal=mod.bal||0;
      const tgt=d.bleedTgt;   // pack-level policy (PackManager::suggestedBleedTargetMv)
      const myHigh=Math.round(Math.max(...(mod.cells||[0]))*1000);   // this module's top cell, mV
      (mod.cells||[]).forEach((v,i)=>{
        const bz=(bal>>i)&1;
        cells+=`<div class="cell${bz?' baln':''}"><span class="cn">C${i+1}${bz?' ▽':''}</span><span class="cv ${vc(v)}">${v.toFixed(3)}</span><div class="bar"><div class="bf" style="width:${barPct(v)}%;background:${v<3.0?'#ef4444':v<3.3?'#f59e0b':'#22c55e'}"></div></div></div>`;
      });
      m.innerHTML+=`<div class="module${mod.faulted?' faulted':''}">
        <h3><span class="src">${mod.src||'?'}${mod.slave?':'+mod.slave:' #'+mod.addr}${bal?'<span class="balbadge">BAL</span>':''}</span><span>${mod.voltage.toFixed(3)}V</span></h3>
        <div class="cells">${cells}</div>
        <div class="temps">T1: ${mod.t1.toFixed(1)}C &nbsp; T2: ${mod.t2.toFixed(1)}C${mod.faulted?' &nbsp; <span class="err">[FAULT]</span>':''}</div>
        <div class="balctl">${(mod.baltgt>0)
          ? `<button class="bbtn stop" onclick="doBal(${mod.bus},${mod.addr},0)">Stop bleed (set ${mod.baltgt}mV)</button>`
          : (myHigh>tgt)
            ? `<button class="bbtn" onclick="doBal(${mod.bus},${mod.addr},${tgt})">Bleed ▼ to ${tgt}mV</button>`
            : `<span class="bbtn muted">in range (&le;${tgt}mV)</span>`}</div>
      </div>`;
    });
  } catch(e){}
}

async function doBal(bus,mod,mv){
  try{
    await fetch('/api/baltest',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({bus,mod,mv})});
    fetchData();
  }catch(e){}
}

async function fetchCAN(){
  try{
    const r=await fetch('/api/can'); const d=await r.json();
    const b=document.getElementById('canBody');
    b.innerHTML=d.map(f=>`<tr><td>${f.ts}</td><td>CAN${f.bus}</td><td style="color:#38bdf8">0x${f.id.toString(16).toUpperCase().padStart(3,'0')}</td><td>${f.len}</td><td>${f.data}</td></tr>`).join('');
  }catch(e){}
}

async function sendCAN(){
  const id=parseInt(document.getElementById('txid').value,16);
  const raw=document.getElementById('txdata').value.trim().split(/\s+/).map(x=>parseInt(x,16));
  const r=await fetch('/api/cantx',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({id,data:raw})});
  const d=await r.json();
  document.getElementById('txresult').textContent=d.ok?'TX OK':('Error: '+d.error);
}

async function fetchSettings(){
  const r=await fetch('/api/settings'); const d=await r.json();
  ['numSeries','numParallel','socLo','socHi','ovSetpoint','uvSetpoint','otSetpoint','utSetpoint','batteryID','logLevel','canInhibitEnabled','wifiMode','wifiSSID'].forEach(k=>{
    const el=document.getElementById(k); if(el) el.value=d[k]!==undefined?d[k]:'';
  });
  // Password is never sent back; leave the field blank (blank on save = keep).
  const wp=document.getElementById('wifiPass'); if(wp) wp.value='';
  const chg=document.getElementById('chargerHeartbeatID');
  if(chg) chg.value='0x'+((d.chargerHeartbeatID||0x305).toString(16).toUpperCase());
  // Per-bus CSC variant + vehicle bus (built from the live bus count)
  const VAR={1:'Mini-E',2:'BMW i3',3:'VW CMU',4:'Pacifica',5:'Fiat 500e',254:'None'};
  const bv=d.busVariant||[]; const nb=d.numBuses||bv.length;
  const rows=document.getElementById('busrows'); rows.innerHTML='';
  for(let b=0;b<nb;b++){
    const cur=bv[b]!==undefined?bv[b]:254;
    let opts=''; [1,2,3,4,5,254].forEach(v=>{opts+=`<option value="${v}"${v===cur?' selected':''}>${VAR[v]}</option>`;});
    rows.innerHTML+=`<div class="sfield"><label>CAN${b} CSC variant</label><select class="busvar" data-bus="${b}">${opts}</select></div>`;
  }
  const vb=document.getElementById('vehicleBus'); vb.innerHTML='';
  for(let b=0;b<nb;b++){ vb.innerHTML+=`<option value="${b}"${b===(d.vehicleBus||0)?' selected':''}>CAN${b}</option>`; }
}

async function saveSettings(){
  const body={
    numSeries:    parseInt(document.getElementById('numSeries').value),
    numParallel:  parseInt(document.getElementById('numParallel').value),
    socLo:        parseFloat(document.getElementById('socLo').value),
    socHi:        parseFloat(document.getElementById('socHi').value),
    ovSetpoint:   parseFloat(document.getElementById('ovSetpoint').value),
    uvSetpoint:   parseFloat(document.getElementById('uvSetpoint').value),
    otSetpoint:   parseFloat(document.getElementById('otSetpoint').value),
    utSetpoint:   parseFloat(document.getElementById('utSetpoint').value),
    batteryID:    parseInt(document.getElementById('batteryID').value),
    logLevel:     parseInt(document.getElementById('logLevel').value),
    canInhibitEnabled: parseInt(document.getElementById('canInhibitEnabled').value),
    chargerHeartbeatID: parseInt(document.getElementById('chargerHeartbeatID').value,16),
    vehicleBus: parseInt(document.getElementById('vehicleBus').value),
    busVariant: [...document.querySelectorAll('.busvar')].sort((a,b)=>a.dataset.bus-b.dataset.bus).map(s=>parseInt(s.value)),
    wifiMode:   parseInt(document.getElementById('wifiMode').value),
    wifiSSID:   document.getElementById('wifiSSID').value,
  };
  // Only send a password if one was typed, so a blank field keeps the stored one.
  const wp=document.getElementById('wifiPass').value; if(wp) body.wifiPass=wp;
  const r=await fetch('/api/settings',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const d=await r.json();
  document.getElementById('saveresult').textContent=d.ok?'Saved OK':('Error: '+d.error);
}

async function reboot(){
  if(!confirm('Reboot BMS?')) return;
  await fetch('/api/reboot',{method:'POST'});
}

async function fetchLog(){
  try{
    const r=await fetch('/api/log'); const t=await r.text();
    const pre=document.getElementById('logpre');
    const atBottom = pre.scrollHeight - pre.scrollTop - pre.clientHeight < 30;
    pre.textContent=t;
    if(atBottom) pre.scrollTop=pre.scrollHeight;
  }catch(e){}
}

fetchData(); fetchCAN(); fetchSettings(); fetchLog();
setInterval(fetchData, 2000);
setInterval(fetchCAN, 2000);
setInterval(fetchLog, 2000);
</script>
</body>
</html>
)rawhtml";

// ---------------------------------------------------------------------------
// WiFiManager
// ---------------------------------------------------------------------------
// Rescue-AP identity: a DISTINCT name from the STA target, so a failed STA
// connect never spawns a twin of the network we are trying to join. Uses the
// AP_SSID/AP_PASSWORD convention (override in secrets.h); defaulted here so the
// build still works without them.
#ifndef AP_SSID
#define AP_SSID      "polybms-setup"
#endif
#ifndef AP_PASSWORD
#define AP_PASSWORD  "polybms-setup"   // >= 8 chars for WPA2; override in secrets.h
#endif

// STA supervisor timing.
static const uint32_t STA_RETRY_MS      = 15000;  // re-kick a stalled connect
static const uint32_t RESCUE_GRACE_MS   = 30000;  // no-connect-since-boot before rescue AP

WiFiManager::WiFiManager()
    : running(false), servicesUp_(false), everConnected_(false),
      rescueApUp_(false), staStartMs_(0), lastRetryMs_(0), ipAddr("") {}

bool WiFiManager::begin()
{
    servicesUp_    = false;
    everConnected_ = false;
    rescueApUp_    = false;

    if (settings.wifiMode == 1) {
        // Station mode - NON-BLOCKING. Kick the connect and return; loop() does
        // the waiting, so CAN and pack protection are never stalled at boot. We
        // never fall back to an AP that clones the STA SSID - a failed connect
        // just keeps retrying, and superviseSta() raises a distinct rescue AP.
        WiFi.persistent(false);
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.setHostname(OTA_HOSTNAME);
        WiFi.begin(settings.wifiSSID[0] ? settings.wifiSSID : STA_SSID,
                   settings.wifiPass[0]  ? settings.wifiPass  : STA_PASSWORD);
        staStartMs_ = lastRetryMs_ = millis();
        ipAddr = "connecting";
        Logger::info("WiFi STA: connecting to SSID=%s (non-blocking)...", settings.wifiSSID);
        // Services (web/OTA/GVRET) are deferred to the first connect; fall
        // through to register the web routes now (they need no network).
    } else {
        // Access point mode
        WiFi.mode(WIFI_AP);
        WiFi.softAP(settings.wifiSSID[0] ? settings.wifiSSID : STA_SSID,
                    settings.wifiPass[0]  ? settings.wifiPass  : STA_PASSWORD);
        ipAddr = WiFi.softAPIP().toString();
        Logger::info("WiFi AP: SSID=%s  IP=%s", settings.wifiSSID, ipAddr.c_str());
    }

    if (server) { server->end(); delete server; server = nullptr; }
    server = new AsyncWebServer(80);

    // --- GET / ---
    server->on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
        req->send_P(200, "text/html", INDEX_HTML);
    });

    // --- GET /api/data ---
    server->on("/api/data", HTTP_GET, [](AsyncWebServerRequest *req) {
        JsonDocument doc;
        doc["packV"]      = bms.getPackVoltage();
        doc["lowCell"]    = bms.getLowCellVolt();
        doc["highCell"]   = bms.getHighCellVolt();
        doc["bleedTgt"]   = bms.suggestedBleedTargetMv();   // mV, pack-low + margin
        doc["avgTemp"]    = bms.getAvgTemperature();
        doc["soc"]        = bms.getSoCPercent();
        doc["numModules"] = bms.getNumModules();
        doc["faulted"]    = bms.isFaultedState();
        doc["chargerActive"] = can.getChargerActive();
        doc["currentA"]   = can.getCanCurrentA();

        JsonArray mods = doc["modules"].to<JsonArray>();
        for (int i = 1; i <= bms.getPoolCount(); i++) {
            BMSModule &m = bms.getModule(i);
            if (!m.isExisting())
                continue;
            JsonObject mo = mods.add<JsonObject>();
            mo["addr"]    = m.getAddress();   // real module address (handle is just a slot)
            mo["src"]     = bms.getSourceLabel(m.getBus());  // e.g. "CAN0" / "UART0"
            mo["slave"]   = m.getLocalLabel();               // source's own id, e.g. "CSC5"
            mo["voltage"] = m.getModuleVoltage();
            mo["t1"]      = m.getTemperature(0);
            mo["t2"]      = m.getTemperature(1);
            mo["faulted"] = (m.getFaults() || m.getAlerts()) ? true : false;
            mo["bal"]     = m.getBalanceMask();   // per-cell bleeding bitmask (0 = none)
            mo["bus"]     = m.getBus();            // numeric bus index (for /api/baltest)
            mo["baltgt"]  = can.getI3BalanceTarget(m.getBus(), m.getAddress()); // 0 = off
            JsonArray cells = mo["cells"].to<JsonArray>();
            for (int c = 0; c < m.getNumCells(); c++)
                cells.add(m.getCellVoltage(c));
        }
        String json; serializeJson(doc, json);
        req->send(200, "application/json", json);
    });

    // --- GET /api/log (in-RAM serial log ring; no serial cable needed) ---
    server->on("/api/log", HTTP_GET, [](AsyncWebServerRequest *req) {
        req->send(200, "text/plain", Logger::logSnapshot());
    });

    // --- GET /api/can ---
    server->on("/api/can", HTTP_GET, [](AsyncWebServerRequest *req) {
        JsonDocument doc;
        JsonArray arr = doc.to<JsonArray>();
        // Walk from oldest to newest
        int start = (canLogCount < CAN_LOG_SIZE) ? 0 : canLogHead;
        for (int n = 0; n < canLogCount; n++) {
            int idx = (start + n) % CAN_LOG_SIZE;
            JsonObject e = arr.add<JsonObject>();
            e["id"]  = canLog[idx].id;
            e["bus"] = canLog[idx].bus;
            e["len"] = canLog[idx].len;
            e["ts"]  = canLog[idx].ts;
            char hex[32] = {0};
            for (int b = 0; b < canLog[idx].len; b++)
                snprintf(hex + b * 3, 4, "%02X ", canLog[idx].data[b]);
            e["data"] = String(hex);
        }
        String json; serializeJson(doc, json);
        req->send(200, "application/json", json);
    });

    // --- GET /api/settings ---
    server->on("/api/settings", HTTP_GET, [](AsyncWebServerRequest *req) {
        JsonDocument doc;
        doc["numSeries"]          = (int)settings.numSeries;
        doc["numParallel"]        = (int)settings.numParallel;
        doc["socLo"]              = settings.socLo;
        doc["socHi"]              = settings.socHi;
        doc["ovSetpoint"]         = settings.OverVSetpoint;
        doc["uvSetpoint"]         = settings.UnderVSetpoint;
        doc["otSetpoint"]         = settings.OverTSetpoint;
        doc["utSetpoint"]         = settings.UnderTSetpoint;
        doc["batteryID"]          = (int)settings.batteryID;
        doc["logLevel"]           = (int)settings.logLevel;
        doc["wifiEnabled"]        = (bool)settings.wifiEnabled;
        doc["wifiMode"]           = (int)settings.wifiMode;   // 0=AP 1=STA
        doc["wifiSSID"]           = settings.wifiSSID;        // password never returned
        doc["canInhibitEnabled"]  = (bool)settings.canInhibitEnabled;
        doc["chargerHeartbeatID"] = (int)settings.chargerHeartbeatID;
        doc["vehicleBus"]         = (int)settings.vehicleBus;
        doc["numBuses"]           = kNumBuses;
        JsonArray bv = doc["busVariant"].to<JsonArray>();
        for (int b = 0; b < kNumBuses; b++)
            bv.add((int)settings.busVariant[b]);
        String json; serializeJson(doc, json);
        req->send(200, "application/json", json);
    });

    // --- POST /api/settings ---
    server->on("/api/settings", HTTP_POST,
        [](AsyncWebServerRequest *req) {},
        nullptr,
        [](AsyncWebServerRequest *req, uint8_t *data, size_t len, size_t, size_t) {
            JsonDocument jdoc;
            if (deserializeJson(jdoc, data, len)) {
                req->send(400, "application/json", "{\"ok\":false,\"error\":\"json\"}"); return;
            }
            JsonObject j = jdoc.as<JsonObject>();
            bool changed = false;
            auto setU8 = [&](const char *k, uint8_t &f, int lo, int hi){
                if(!j[k].isNull()){int v=j[k];if(v>=lo&&v<=hi){f=(uint8_t)v;changed=true;}}
            };
            auto setF = [&](const char *k, float &f, float lo, float hi){
                if(!j[k].isNull()){float v=j[k];if(v>=lo&&v<=hi){f=v;changed=true;}}
            };
            setU8("numSeries",   settings.numSeries,   1, 20);
            setU8("numParallel", settings.numParallel,  1, 4);
            setF("socLo",        settings.socLo,        10.0f, 40.0f);
            setF("socHi",        settings.socHi,        20.0f, 60.0f);
            setF("ovSetpoint",   settings.OverVSetpoint, 3.0f, 5.0f);
            setF("uvSetpoint",   settings.UnderVSetpoint,2.0f, 4.0f);
            setF("otSetpoint",   settings.OverTSetpoint, 20.0f,80.0f);
            setF("utSetpoint",   settings.UnderTSetpoint,-40.0f,20.0f);
            setU8("batteryID",   settings.batteryID,   1, 14);
            setU8("logLevel",    settings.logLevel,     0, 4);
            if(!j["canInhibitEnabled"].isNull()){ settings.canInhibitEnabled=(j["canInhibitEnabled"].as<int>()!=0)?1:0; changed=true; }
            if(!j["chargerHeartbeatID"].isNull()){ int v=j["chargerHeartbeatID"]; if(v>0&&v<=0x7FF){settings.chargerHeartbeatID=(uint32_t)v;changed=true;} }
            if(!j["vehicleBus"].isNull()){ int v=j["vehicleBus"]; if(v>=0&&v<kNumBuses){settings.vehicleBus=(uint8_t)v;changed=true;} }
            // WiFi: mode + SSID always applied; password only when non-empty so a
            // blank field keeps the stored one. Takes effect on next reboot.
            if(!j["wifiMode"].isNull()){ int v=j["wifiMode"]; if(v==0||v==1){ settings.wifiMode=(uint8_t)v; changed=true; } }
            if(!j["wifiSSID"].isNull()){ const char* s=j["wifiSSID"]; if(s){ strncpy(settings.wifiSSID,s,sizeof(settings.wifiSSID)-1); settings.wifiSSID[sizeof(settings.wifiSSID)-1]=0; changed=true; } }
            if(!j["wifiPass"].isNull()){ const char* s=j["wifiPass"]; if(s&&s[0]){ strncpy(settings.wifiPass,s,sizeof(settings.wifiPass)-1); settings.wifiPass[sizeof(settings.wifiPass)-1]=0; changed=true; } }
            JsonArray bv=j["busVariant"].as<JsonArray>();
            if(bv){ int b=0; for(JsonVariant x: bv){ if(b<kNumBuses){ int vv=x.as<int>(); if(vv>=0&&vv<=0xFF&&cscVariantValid((uint8_t)vv)){ settings.busVariant[b]=(uint8_t)vv; can.bindBusVariant(b); changed=true; } } b++; } }
            if(changed){ settingsSave(settings); }
            req->send(200,"application/json",changed?"{\"ok\":true}":"{\"ok\":false,\"error\":\"no valid fields\"}");
        }
    );

    // --- POST /api/cantx ---
    server->on("/api/cantx", HTTP_POST,
        [](AsyncWebServerRequest *req) {},
        nullptr,
        [](AsyncWebServerRequest *req, uint8_t *data, size_t len, size_t, size_t) {
            JsonDocument jdoc;
            if (deserializeJson(jdoc, data, len)) {
                req->send(400,"application/json","{\"ok\":false,\"error\":\"json\"}"); return;
            }
            uint32_t id  = jdoc["id"] | 0;
            JsonArray arr = jdoc["data"].as<JsonArray>();
            if (!arr || arr.size() < 1 || arr.size() > 8 || id > 0x7FF) {
                req->send(400,"application/json","{\"ok\":false,\"error\":\"bad params\"}"); return;
            }
            uint8_t txdata[8]={};
            uint8_t txlen=0;
            for (JsonVariant b: arr)
                txdata[txlen++]=b.as<uint8_t>();
            twai_message_t msg={};
            msg.identifier=id; msg.extd=0; msg.data_length_code=txlen;
            memcpy(msg.data, txdata, txlen);
            esp_err_t res=twai_transmit(&msg, pdMS_TO_TICKS(10));
            if(res==ESP_OK){
                wifiLogCAN(0, id, txdata, txlen);   // web TX goes out the TWAI (bus 0)
                req->send(200,"application/json","{\"ok\":true}");
            } else {
                char buf[64]; snprintf(buf,sizeof(buf),"{\"ok\":false,\"error\":\"TWAI 0x%02X\"}",res);
                req->send(200,"application/json",buf);
            }
        }
    );

    // --- POST /api/baltest -> manual i3 bleed {bus, mod, mv} (mv 0 = stop) ---
    server->on("/api/baltest", HTTP_POST,
        [](AsyncWebServerRequest *req) {},
        nullptr,
        [](AsyncWebServerRequest *req, uint8_t *data, size_t len, size_t, size_t) {
            JsonDocument jdoc;
            if (deserializeJson(jdoc, data, len)) {
                req->send(400,"application/json","{\"ok\":false,\"error\":\"json\"}"); return;
            }
            int bus = jdoc["bus"] | -1;
            int mod = jdoc["mod"] | -1;
            int mv  = jdoc["mv"]  | -1;
            int en  = jdoc["en"]  | 0x28;   // byte[4] enable encoding (default 0x28)
            if (bus < 0 || mod < 1 || mv < 0 || mv > 4500) {
                req->send(400,"application/json","{\"ok\":false,\"error\":\"bad params\"}"); return;
            }
            can.setI3BalanceTarget(bus, mod, (uint16_t)mv, (uint8_t)en);
            req->send(200,"application/json","{\"ok\":true}");
        }
    );

    // --- POST /api/reboot ---
    server->on("/api/reboot", HTTP_POST, [](AsyncWebServerRequest *req) {
        req->send(200, "application/json", "{\"ok\":true}");
        delay(500);
        ESP.restart();
    });

#if defined(HAS_DISPLAY)
    // --- GET /screenshot.bmp (display-bearing boards) ---
    // First hit requests a capture and returns 503; once the display loop has
    // taken the snapshot, a repeat hit streams the BMP. The image is sent with a
    // chunked response (small per-chunk copies, no second full-size buffer) and
    // freed in onDisconnect, so ~115 KB of internal RAM is held only while the
    // transfer is live - the PSRAM-less Dial starves its TCP stack otherwise. A
    // capture never runs while a transfer is in flight, so the buffer is never
    // freed under a response still sending. Poll in a short retry loop; navigate
    // the UI between captures to grab each page.
    server->on("/screenshot.bmp", HTTP_GET, [](AsyncWebServerRequest *req) {
        size_t len = 0;
        const uint8_t *bmp = screenshotBeginSend(&len);
        if (bmp && len) {
            AsyncWebServerResponse *resp = req->beginChunkedResponse("image/bmp",
                [bmp, len](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
                    size_t remaining = (index < len) ? (len - index) : 0;
                    size_t n = remaining < maxLen ? remaining : maxLen;
                    if (n)
                        memcpy(buffer, bmp + index, n);
                    return n;   // 0 => response complete
                });
            resp->addHeader("Cache-Control", "no-store");
            req->onDisconnect([]() { screenshotEndSend(); });
            req->send(resp);
        } else {
            screenshotRequest();
            req->send(503, "text/plain", "capturing - retry\n");
        }
    });
#endif

    // --- OTA firmware update ---
    //   GET  /update  -> minimal browser upload form (also the target the
    //                    dashboard's "Update BMS" button POSTs to)
    //   POST /update  -> multipart .bin, written to the inactive OTA slot.
    // The pack loses cell monitoring for the few seconds of flash + reboot, so
    // we refuse while charging or under load — flash it at rest.
    server->on("/update", HTTP_GET, [](AsyncWebServerRequest *req) {
        req->send(200, "text/html",
            "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
            "<h3>BMS firmware update</h3>"
            "<form method=POST action=/update enctype=multipart/form-data>"
            "<input type=file name=firmware accept=.bin required> "
            "<input type=submit value=Flash></form>"
            "<p>Flash at rest only (not charging/driving). Reboots on success.</p>");
    });

    server->on("/update", HTTP_POST,
        [](AsyncWebServerRequest *req) {
            bool ok = s_otaOk && !Update.hasError();
            AsyncWebServerResponse *resp = req->beginResponse(
                ok ? 200 : 500, "text/plain",
                ok ? "OK - rebooting\n" : (s_otaMsg ? s_otaMsg : "update failed\n"));
            resp->addHeader("Connection", "close");
            req->send(resp);
            if (ok) { delay(300); ESP.restart(); }
        },
        [](AsyncWebServerRequest *req, String filename, size_t index,
           uint8_t *data, size_t len, bool final) {
            if (index == 0) {
                s_otaOk = false; s_otaMsg = nullptr;
                if (!otaSafeNow()) {
                    s_otaMsg = "refused: pack under load/charging - flash at rest\n";
                    Logger::error("OTA refused: pack not at rest");
                    return;                         // never begin -> body discarded
                }
                Logger::info("OTA: start '%s'", filename.c_str());
                if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                    Update.printError(Serial);
                    s_otaMsg = "Update.begin failed\n";
                    return;
                }
                s_otaOk = true;                     // provisional until an error
            }
            if (!s_otaOk)
                return;  // rejected / already failed
            if (Update.write(data, len) != len) {
                Update.printError(Serial);
                s_otaOk = false; s_otaMsg = "flash write error\n";
                return;
            }
            if (final) {
                if (Update.end(true)) {
                    Logger::info("OTA: complete, %u bytes", (unsigned)(index + len));
                } else {
                    Update.printError(Serial);
                    s_otaOk = false; s_otaMsg = "Update.end failed\n";
                }
            }
        });

    server->onNotFound([](AsyncWebServerRequest *req) {
        req->send(404, "text/plain", "Not found");
    });

    // Manager is active either way so loop() gets serviced. In AP mode the
    // interface already has an IP, so start the net services now; in STA mode
    // they are deferred until superviseSta() sees the first connect.
    running = true;
    if (settings.wifiMode == 1)
        return true;

    startNetServices();
    return true;
}

// Start the web server, OTA and GVRET. Requires an interface with an IP.
void WiFiManager::startNetServices()
{
    if (servicesUp_)
        return;

    // --- ArduinoOTA (espota / pio -t upload) — shares the OTA slots with the
    // HTTP /update path; only one runs at a time. Serviced from loop() and
    // gated to at-rest via otaSafeNow().
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { Logger::info("OTA (espota): start"); });
    ArduinoOTA.onEnd([]()   { Logger::info("OTA (espota): done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t e) {
        Logger::error("OTA (espota): error %u", (unsigned)e); });
    ArduinoOTA.begin();
    s_otaReady = true;

    if (server)
        server->begin();
    gvret.begin();          // GVRET/SavvyCAN: TCP :23 + UDP announce :17222
    servicesUp_ = true;
    Logger::console("HTTP server started: http://%s", ipAddr.c_str());
}

void WiFiManager::end()
{
    gvret.stop();
    if (server) { server->end(); delete server; server = nullptr; }
    // Tear down both roles - STA mode may also have a rescue AP up (AP_STA).
    WiFi.disconnect(true);
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    running        = false;
    servicesUp_    = false;
    everConnected_ = false;
    rescueApUp_    = false;
    Logger::info("WiFi stopped");
}

bool   WiFiManager::isRunning() const { return running; }
String WiFiManager::getIP()     const { return ipAddr; }
void   WiFiManager::loop()
{
    // STA mode supervises its own connection; AP mode is up from begin().
    if (settings.wifiMode == 1)
        superviseSta();

    if (!servicesUp_)
        return;   // nothing bound to the network yet

    // Service espota only while the pack is at rest (see otaSafeNow); a flash
    // attempt under load simply won't be accepted until current stops.
    if (s_otaReady && otaSafeNow())
        ArduinoOTA.handle();
    gvret.loop();   // service GVRET: announce, accept SavvyCAN, drain frames
}

// STA connection manager, ticked from loop(). Non-blocking throughout: it never
// delays, so CAN and pack protection keep running regardless of WiFi state.
void WiFiManager::superviseSta()
{
    bool connected = (WiFi.status() == WL_CONNECTED);

    if (connected) {
        if (!everConnected_) {
            everConnected_ = true;
            ipAddr = WiFi.localIP().toString();
            Logger::console("WiFi STA: connected, IP=%s", ipAddr.c_str());
            // If a rescue AP was raised while we were offline, drop it and go
            // back to pure STA now that the real network is up.
            if (rescueApUp_) {
                WiFi.softAPdisconnect(true);
                WiFi.mode(WIFI_STA);
                rescueApUp_ = false;
                Logger::info("WiFi: rescue AP down, STA connected");
            }
            startNetServices();
        } else if (ipAddr != WiFi.localIP().toString()) {
            ipAddr = WiFi.localIP().toString();   // DHCP lease changed
        }
        return;
    }

    // Not connected. Keep re-kicking the connect; setAutoReconnect handles most
    // drops, but an explicit retry covers "AP was never there at boot".
    uint32_t now = millis();
    if (now - lastRetryMs_ >= STA_RETRY_MS) {
        lastRetryMs_ = now;
        WiFi.reconnect();
        Logger::info("WiFi STA: still connecting to SSID=%s ...", settings.wifiSSID);
    }

    // If we have NEVER connected since begin() and the grace window has passed,
    // bring up a distinct-named rescue AP (AP_STA) so the device stays reachable
    // for reconfiguration while STA keeps trying underneath. We never raise it
    // after a successful connect - a later drop just reconnects.
    if (!everConnected_ && !rescueApUp_ && (now - staStartMs_ >= RESCUE_GRACE_MS)) {
        WiFi.mode(WIFI_AP_STA);
        if (WiFi.softAP(AP_SSID, AP_PASSWORD)) {
            rescueApUp_ = true;
            ipAddr = WiFi.softAPIP().toString();
            Logger::warn("WiFi STA unreachable; rescue AP up: SSID=%s IP=%s",
                         AP_SSID, ipAddr.c_str());
            // The web UI/OTA/GVRET can serve on the rescue AP too.
            startNetServices();
        }
    }
}
