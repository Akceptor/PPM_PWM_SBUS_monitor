#include "Remote.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "Globals.h"
#include "Waveform.h"

// Provided by the .ino / other modules:
extern void startSelectedProtocol();
extern void stopAllProtocols();
extern const char* getTypeName(SignalType type);
extern void handleInterrupt();   // PPM/PWM edge ISR (PPM_PWM.cpp)

// Detect-on-demand: a Detect request is captured raw (own edge capture) so it
// works regardless of which protocol is selected, and only when nothing is
// running. The request is flagged here (async task) and serviced in remoteLoop
// (loop context) so we never block the async task.
static volatile bool g_detectRequest = false;

static const char* AP_SSID = "RC-Monitor";
static const IPAddress AP_IP(10, 0, 0, 1);
static const IPAddress AP_GW(10, 0, 0, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

extern const char REMOTE_PAGE[] PROGMEM; // defined at the bottom of this file

static SignalType typeFromName(const char* s) {
  if (!strcmp(s, "PWM")) return PWM;
  if (!strcmp(s, "PPM")) return PPM;
  if (!strcmp(s, "SBUS")) return SBUS;
  if (!strcmp(s, "CRSF")) return CRSF;
  return NONE;
}

static void applyParam(const char* key, long value) {
  if (!strcmp(key, "baud")) crsf_baud = (uint32_t)value;
  else if (!strcmp(key, "invert")) { sbus_inverted = value; crsf_inverted = value; }
  else if (!strcmp(key, "channels")) ppm_channels = (uint8_t)value;
  else if (!strcmp(key, "frame_ms")) ppm_frame_ms = (uint16_t)value; // tenths of ms
  else if (!strcmp(key, "stop_us")) ppm_stop_us = (uint16_t)value;
  else if (!strcmp(key, "polarity")) ppm_is_positive = value;
}

static void broadcastDetect(const DetectResult &d) {
  StaticJsonDocument<256> doc;
  doc["t"] = "detect";
  doc["valid"] = d.valid;
  doc["type"] = getTypeName(d.type);
  doc["channels"] = d.channels;
  doc["frame_ms"] = d.frame_ms;
  doc["freq_hz"] = d.freq_hz;
  doc["positive"] = d.positive;
  doc["pulse_us"] = d.pulse_us;
  doc["sync_us"] = d.sync_us;
  // Apply detected params so the engine is ready to start.
  if (d.valid) {
    selected_type = d.type;
    ppm_is_positive = d.positive;
    if (d.type == PPM) ppm_stop_us = d.pulse_us;
  }
  char buf[256];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  ws.textAll(buf, len);
}

static void handleCommand(AsyncWebSocketClient *client, const char *data, size_t len) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, data, len)) return; // ignore malformed
  const char *cmd = doc["cmd"] | "";
  if (!strcmp(cmd, "select")) {
    SignalType t = typeFromName(doc["type"] | "");
    if (t != NONE) selected_type = t;
  } else if (!strcmp(cmd, "setParam")) {
    applyParam(doc["key"] | "", doc["value"] | 0L);
  } else if (!strcmp(cmd, "start")) {
    startSelectedProtocol();   // sets active_type; remote_mode stays true
    remote_mode = true;        // defensive: ensure we stay in remote mode
  } else if (!strcmp(cmd, "stop")) {
    // Stop the protocol but stay in remote mode.
    SerialRX.end();
    detachInterrupt(digitalPinToInterrupt(SIGNAL_PIN));
    serial_active = false;
    active_type = NONE;
    signal_detected = false;
    for (int i = 0; i < 16; i++) channels[i] = 0;
  } else if (!strcmp(cmd, "detect")) {
    // Only meaningful when nothing is running; serviced in remoteLoop().
    if (active_type == NONE) g_detectRequest = true;
  }
}

static void onWsEvent(AsyncWebSocket *s, AsyncWebSocketClient *client,
                      AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->final && info->index == 0 && info->len == len &&
        info->opcode == WS_TEXT) {
      handleCommand(client, (const char *)data, len);
    }
  }
}

void remoteBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
  WiFi.softAP(AP_SSID);
  WiFi.setSleep(false);   // disable modem sleep: removes ~100-200ms WS latency
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send_P(200, "text/html", REMOTE_PAGE);
  });
  server.begin();
}

void remoteEnd() {
  ws.closeAll();
  server.end();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
}

int remoteClientCount() {
  return ws.count();
}

// --- status + waveform broadcast ----------------------------------------
//
// All messages are serialized into this single reused buffer and handed to
// ws.textAll(buf, len), which copies it synchronously. This avoids allocating
// and freeing multi-KB Strings every cycle, which fragments the heap over time
// and eventually crashes AsyncTCP. Reused safely because remoteLoop() is only
// ever called from loop() (single-threaded) and sends are sequential.
static char txbuf[2048];

static size_t buildStatus() {
  StaticJsonDocument<768> doc;
  doc["t"] = "status";
  doc["active"] = getTypeName(active_type);
  doc["running"] = (active_type != NONE);
  bool valid = signal_detected && (micros() - last_edge_time < 500000);
  doc["signal"] = valid;
  uint32_t pkt = (active_type == CRSF) ? crsf_valid_frame_count
                : (active_type == SBUS) ? sbus_valid_frame_count : 0;
  doc["pkt"] = pkt;
  if (active_type == PWM) {
    doc["freq"] = last_cycle_time > 0 ? 1000000.0 / last_cycle_time : 0;
    doc["width"] = last_high_duration;
  }
  int chCount = 0;
  if (active_type == PPM) chCount = ppm_channels;
  else if (active_type == SBUS || active_type == CRSF) chCount = 16;
  JsonArray ch = doc.createNestedArray("ch");
  for (int i = 0; i < chCount; i++) ch.add(channels[i]);
  return serializeJson(doc, txbuf, sizeof(txbuf));
}

static size_t buildWaveform() {
  static EdgeSample e[EDGE_BUFFER_SIZE];
  int n = snapshotEdges(e, EDGE_BUFFER_SIZE);

  StaticJsonDocument<1536> doc;
  doc["t"] = "wave";
  JsonArray ts = doc.createNestedArray("t_us");
  JsonArray lv = doc.createNestedArray("lvl");

  if (n > 1) {
    // Show a short window: ~3 periods (PWM) / ~1.5 frames (PPM). Keeps the plot
    // readable and the payload tiny.
    uint8_t trigLevel = ppm_is_positive ? 1 : 0; // a pulse's leading edge -> this level
    uint32_t span;
    if (active_type == PWM) {
      uint32_t period = last_cycle_time ? last_cycle_time : 20000; // us
      span = period * 3;
    } else { // PPM: ppm_frame_ms is stored in tenths of a ms
      uint32_t frame = ppm_frame_ms ? (uint32_t)ppm_frame_ms * 100 : 22500; // us
      span = frame + frame / 2;
    }
    uint32_t newest = e[n - 1].t;

    // TRIGGER: anchor the trace to the most recent pulse leading edge that still
    // has a full `span` of data after it. For PPM the trigger is a *frame start*
    // (a leading edge preceded by a sync gap), so frames don't slide. Anchoring
    // every snapshot to the same feature is what stops the trace from rolling.
    int trig = -1;
    for (int i = n - 1; i >= 1; i--) {
      if (e[i].level != trigLevel) continue;       // not a leading edge
      if (newest - e[i].t < span) continue;        // need a full span after it
      if (active_type != PWM) {                    // PPM: require a sync gap before it
        int p = i - 1;
        while (p >= 0 && e[p].level != trigLevel) p--;
        if (p < 0 || (e[i].t - e[p].t) <= 2500) continue; // 2500us = sync threshold
      }
      trig = i;
      break;
    }
    // Fallback before enough data is buffered: most-recent time window.
    if (trig < 0) {
      trig = n - 1;
      while (trig > 0 && (newest - e[trig - 1].t) <= span) trig--;
    }

    uint32_t base = e[trig].t;
    // Draw the leading edge itself as a vertical line at x=0 (inactive -> active).
    uint8_t lastLvl = trigLevel ? 0 : 1;
    ts.add(0); lv.add(lastLvl);
    for (int i = trig; i < n && (e[i].t - base) <= span; i++) {
      ts.add(e[i].t - base);
      lv.add(e[i].level);
      lastLvl = e[i].level;
    }
    // Pin the right edge at a fixed time so the horizontal scale never changes.
    ts.add(span); lv.add(lastLvl);
    doc["span"] = span; // for the time axis

    // ---- Raw live measurements (independent of channel decode) ----
    if (active_type == PWM) {
      // Average high (pulse) and low (gap) segment durations across the window.
      uint32_t hiSum = 0, loSum = 0; uint16_t hiN = 0, loN = 0;
      for (int i = trig; i < n - 1 && (e[i].t - base) <= span; i++) {
        uint32_t d = e[i + 1].t - e[i].t;
        if (e[i].level == trigLevel) { hiSum += d; hiN++; }
        else { loSum += d; loN++; }
      }
      uint32_t pw = hiN ? hiSum / hiN : 0;
      uint32_t gp = loN ? loSum / loN : 0;
      doc["pw"] = pw; doc["gap"] = gp; doc["per"] = pw + gp;
    } else { // PPM
      // One frame, anchored at the trigger (a frame start): count channel
      // intervals (<2500us between leading edges) until the next sync gap.
      uint32_t prevLead = 0; bool have = false; int ch = 0; uint32_t frameLen = 0;
      uint32_t pwSum = 0; uint16_t pwN = 0; uint32_t maxGap = 0;
      for (int i = trig; i < n; i++) {
        if (i < n - 1) {
          uint32_t d = e[i + 1].t - e[i].t;
          if (d > maxGap) maxGap = d;                 // sync gap = largest segment
          if (e[i].level == trigLevel && d < 2500) { pwSum += d; pwN++; } // separators
        }
        if (e[i].level == trigLevel) {                // leading edge
          if (have) {
            if (e[i].t - prevLead > 2500) { frameLen = e[i].t - base; break; } // next frame
            else ch++;
          }
          prevLead = e[i].t; have = true;
        }
      }
      doc["frame"] = frameLen; doc["npulse"] = ch;
      doc["sync"] = maxGap; doc["pw"] = pwN ? pwSum / pwN : 0;
    }
  }
  return serializeJson(doc, txbuf, sizeof(txbuf));
}

// Non-blocking raw-edge capture for Detect. Runs in loop() context so it never
// blocks the async task. Works for any selected protocol because it attaches
// the edge ISR itself and only runs while nothing else is processing.
static void serviceDetect() {
  static uint8_t dstate = 0;   // 0 = idle, 1 = capturing
  static uint32_t dstart = 0;

  if (dstate == 0) {
    if (g_detectRequest) {
      g_detectRequest = false;
      if (active_type != NONE) return;   // never capture while a protocol runs
      portENTER_CRITICAL(&edge_mux);
      edge_head = 0;
      edge_total = 0;
      portEXIT_CRITICAL(&edge_mux);
      signal_detected = false;
      pinMode(SIGNAL_PIN, INPUT);
      attachInterrupt(digitalPinToInterrupt(SIGNAL_PIN), handleInterrupt, CHANGE);
      dstart = millis();
      dstate = 1;
    }
  } else { // capturing
    bool enough = edge_total >= 200;
    bool timeout = (millis() - dstart) >= 300;
    if (enough || timeout) {
      detachInterrupt(digitalPinToInterrupt(SIGNAL_PIN));
      DetectResult d = detectSignal();
      broadcastDetect(d);
      dstate = 0;
    }
  }
}

void remoteLoop() {
  ws.cleanupClients();
  serviceDetect();
  if (ws.count() == 0) return;

  // Defense in depth: if the largest allocatable block is low, skip this cycle
  // rather than fragment the heap further.
  if (ESP.getMaxAllocHeap() < 8192) return;

  static uint32_t lastStatus = 0;
  static uint32_t lastWave = 0;
  uint32_t nowMs = millis();

  // Only send when every client's queue can accept it. This prevents a
  // backlog of stale frames (which is what shows up as UI "lag").
  if (nowMs - lastStatus >= 150 && ws.availableForWriteAll()) {
    lastStatus = nowMs;
    size_t len = buildStatus();
    ws.textAll(txbuf, len);
  }
  if ((active_type == PWM || active_type == PPM) &&
      nowMs - lastWave >= 250 && ws.availableForWriteAll()) {
    lastWave = nowMs;
    size_t len = buildWaveform();
    ws.textAll(txbuf, len);
  }
}

// --- embedded web page ---------------------------------------------------

const char REMOTE_PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RC Signal Monitor</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#0f1115;color:#d8dee9}
.bar{display:flex;justify-content:space-between;align-items:center;padding:10px 14px;background:#161922;border-bottom:1px solid #2a2f3a}
.bar b{color:#88c0d0}.status{font-size:12px;color:#a3be8c}
.sec{padding:12px 14px;border-bottom:1px solid #2a2f3a}
.lbl{font-size:11px;letter-spacing:.08em;color:#7b8494;text-transform:uppercase;margin-bottom:6px}
.protos{display:flex;gap:6px;flex-wrap:wrap}
.proto{padding:6px 12px;border-radius:6px;background:#2a2f3a;cursor:pointer;user-select:none}
.proto.sel{background:#5e81ac;color:#fff}.proto.detect{background:#bf616a;color:#fff}
.params{margin-top:10px;display:flex;gap:14px;align-items:center;flex-wrap:wrap;font-size:13px}
.params label{color:#b8c0cc}.params select,.params input{background:#11131a;color:#d8dee9;border:1px solid #2a2f3a;border-radius:4px;padding:3px 6px}
button.go{margin-left:auto;background:#a3be8c;color:#11131a;border:none;border-radius:6px;padding:6px 18px;font-weight:600;cursor:pointer}
button.stop{background:#bf616a;color:#fff}
.row{display:flex;align-items:center;gap:8px;font-size:12px;margin:3px 0}
.row .n{width:30px;color:#7b8494}.track{flex:1;height:10px;background:#2a2f3a;border-radius:5px;overflow:hidden}
.fill{height:100%;background:#88c0d0;width:0}.val{width:42px;text-align:right}
#bars{display:grid;grid-template-columns:1fr 1fr;gap:0 18px}
canvas{width:100%;height:140px;background:#11131a;border-radius:6px;display:block}
.det{font-size:12px;color:#ebcb8b;margin-bottom:6px}
.hidden{display:none}
.proto.disabled{opacity:.35;pointer-events:none}
.params select:disabled,.params input:disabled{opacity:.4}
</style></head><body>
<div class="bar"><b>RC Signal Monitor</b><span class="status" id="st">connecting&hellip;</span></div>

<div class="sec">
  <div class="lbl">Protocol</div>
  <div class="protos" id="protos">
    <span class="proto" data-t="PWM">PWM</span>
    <span class="proto" data-t="PPM">PPM</span>
    <span class="proto" data-t="SBUS">SBUS</span>
    <span class="proto" data-t="CRSF">CRSF</span>
    <span class="proto detect" id="detectBtn">&#9889; Detect</span>
  </div>
  <div class="params" id="params"></div>
</div>

<div class="sec">
  <div class="lbl">Channels &middot; <span id="pkt">0</span> pkt/s</div>
  <div id="bars"></div>
  <div id="pwmInfo" class="hidden" style="font-size:13px;margin-top:6px"></div>
</div>

<div class="sec" id="waveSec">
  <div class="lbl">Waveform (PPM/PWM)</div>
  <div class="det" id="detInfo"></div>
  <canvas id="wave" width="600" height="140"></canvas>
  <div class="det" id="waveInfo" style="color:#88c0d0"></div>
</div>

<script>
let sel="CRSF", running=false, prevRunning=null, ws, lastPkt=0, lastPktT=0;
function send(o){ if(ws&&ws.readyState==1) ws.send(JSON.stringify(o)); }

function renderProtos(){
  document.querySelectorAll('.proto[data-t]').forEach(p=>{
    p.classList.toggle('sel', p.dataset.t==sel);
    p.classList.toggle('disabled', running);   // no switching while running
    p.onclick=()=>{ if(running) return; sel=p.dataset.t; send({cmd:'select',type:sel}); renderProtos(); renderParams(); };
  });
  // Detect is available only when idle.
  document.getElementById('detectBtn').classList.toggle('disabled', running);
}
function renderParams(){
  const c=document.getElementById('params'); c.innerHTML='';
  const add=(html)=>{ const d=document.createElement('span'); d.innerHTML=html; c.appendChild(d); };
  if(sel=='CRSF'){
    add('<label>Baud <select id="p_baud"><option>420000</option><option>400000</option><option>115200</option></select></label>');
    add('<label>Invert <input type="checkbox" id="p_inv"></label>');
  } else if(sel=='SBUS'){
    add('<label>Invert <input type="checkbox" id="p_inv" checked></label>');
  } else if(sel=='PPM'){
    add('<label>Channels <select id="p_ch"><option>8</option><option>12</option><option>16</option></select></label>');
    add('<label>Polarity <select id="p_pol"><option value="1">POS (+)</option><option value="0">NEG (-)</option></select></label>');
  }
  const b=document.createElement('button'); b.className='go'+(running?' stop':'');
  b.textContent=running?'Stop':'Start';
  b.onclick=()=>{ if(running){send({cmd:'stop'});} else {pushParams(); send({cmd:'start'});} };
  c.appendChild(b);
  const baud=document.getElementById('p_baud'); if(baud) baud.onchange=()=>send({cmd:'setParam',key:'baud',value:+baud.value});
  const inv=document.getElementById('p_inv'); if(inv) inv.onchange=()=>send({cmd:'setParam',key:'invert',value:inv.checked?1:0});
  const ch=document.getElementById('p_ch'); if(ch) ch.onchange=()=>send({cmd:'setParam',key:'channels',value:+ch.value});
  const pol=document.getElementById('p_pol'); if(pol) pol.onchange=()=>send({cmd:'setParam',key:'polarity',value:+pol.value});
  c.querySelectorAll('select,input').forEach(el=>el.disabled=running); // lock params while running
  document.getElementById('waveSec').classList.toggle('hidden', !(sel=='PWM'||sel=='PPM'));
}
function pushParams(){
  const baud=document.getElementById('p_baud'); if(baud) send({cmd:'setParam',key:'baud',value:+baud.value});
  const inv=document.getElementById('p_inv'); if(inv) send({cmd:'setParam',key:'invert',value:inv.checked?1:0});
  const ch=document.getElementById('p_ch'); if(ch) send({cmd:'setParam',key:'channels',value:+ch.value});
  const pol=document.getElementById('p_pol'); if(pol) send({cmd:'setParam',key:'polarity',value:+pol.value});
}
document.getElementById('detectBtn').onclick=()=>{ if(running) return; send({cmd:'detect'}); };

function renderBars(arr){
  const c=document.getElementById('bars');
  if(c.children.length!=arr.length){
    c.innerHTML='';
    arr.forEach((_,i)=>{ const d=document.createElement('div'); d.className='row';
      d.innerHTML='<span class="n">C'+(i+1)+'</span><div class="track"><div class="fill"></div></div><span class="val"></span>';
      c.appendChild(d); });
  }
  arr.forEach((v,i)=>{ const r=c.children[i];
    const pct=Math.max(0,Math.min(100,((v-988)/(2012-988))*100));
    r.querySelector('.fill').style.width=pct+'%'; r.querySelector('.val').textContent=v; });
}
function us(v){ return v>=2000 ? (v/1000).toFixed(2)+' ms' : Math.round(v)+' µs'; }
function drawWave(d){
  const t=d.t_us||[], lvl=d.lvl||[];
  const cv=document.getElementById('wave'), x=cv.getContext('2d');
  x.clearRect(0,0,cv.width,cv.height);
  const wi=document.getElementById('waveInfo');
  if(t.length<2){ wi.textContent=''; return; }
  const span=d.span||t[t.length-1]||1, sx=cv.width/span, hi=16, lo=84;
  // time axis: gridlines + labels
  const ticks=5;
  x.font='10px system-ui'; x.lineWidth=1;
  for(let k=0;k<=ticks;k++){
    const tt=span*k/ticks, px=Math.min(Math.max(tt*sx,0.5),cv.width-0.5);
    x.strokeStyle='#222833'; x.beginPath(); x.moveTo(px,8); x.lineTo(px,96); x.stroke();
    x.fillStyle='#7b8494';
    const lbl = span>=2000 ? (tt/1000).toFixed(span>=20000?1:2)+'ms' : Math.round(tt)+'µs';
    x.textAlign = k==0?'left':(k==ticks?'right':'center');
    x.fillText(lbl, px, 112);
  }
  // trace
  x.strokeStyle='#ebcb8b'; x.lineWidth=2; x.beginPath();
  let py=lvl[0]?hi:lo; x.moveTo(0,py);
  for(let i=0;i<t.length;i++){ const px=t[i]*sx, y=lvl[i]?hi:lo;
    x.lineTo(px,py); x.lineTo(px,y); py=y; }
  x.stroke();
  // raw readout
  if(d.per!==undefined){
    wi.textContent='Pulse '+us(d.pw)+' · Gap '+us(d.gap)+' · Period '+us(d.per)+' ('+(d.per?(1e6/d.per).toFixed(0):0)+' Hz)';
  } else if(d.frame!==undefined){
    wi.textContent='Frame '+us(d.frame)+' · '+d.npulse+' pulses · Sync gap '+us(d.sync)+' · Pulse '+us(d.pw);
  } else wi.textContent='';
}
function onMsg(m){
  const d=JSON.parse(m);
  if(d.t=='status'){
    running=d.running;
    document.getElementById('st').textContent=(d.signal?'● ':'○ ')+d.active+(d.running?' active':' idle');
    const now=performance.now();
    if(lastPktT){ const dt=(now-lastPktT)/1000; const rate=Math.max(0,Math.round((d.pkt-lastPkt)/dt)); document.getElementById('pkt').textContent=rate; }
    lastPkt=d.pkt; lastPktT=now;
    renderBars(d.ch||[]);
    const pi=document.getElementById('pwmInfo');
    if(d.active=='PWM'){ pi.classList.remove('hidden'); pi.textContent='Freq: '+(d.freq||0).toFixed(1)+' Hz · Width: '+(d.width||0)+' us'; }
    else pi.classList.add('hidden');
    // Only rebuild controls when the run-state flips (otherwise dropdowns reset).
    if(running!==prevRunning){ prevRunning=running; renderProtos(); renderParams(); }
  } else if(d.t=='wave'){
    drawWave(d);
  } else if(d.t=='detect'){
    const di=document.getElementById('detInfo');
    if(!d.valid){ di.textContent='Detect: no signal / undetermined'; return; }
    if(d.type=='PPM'){ di.textContent='Detected PPM · '+d.channels+'ch · '+d.frame_ms.toFixed(1)+'ms · sync '+d.sync_us+'us · '+(d.positive?'+':'-')+'pol'; sel='PPM'; }
    else { di.textContent='Detected PWM · '+d.freq_hz.toFixed(1)+'Hz · width '+d.pulse_us+'us · '+(d.positive?'+':'-')+'pol'; sel='PWM'; }
    renderProtos(); renderParams();
  }
}
function connect(){
  ws=new WebSocket('ws://'+location.host+'/ws');
  ws.onmessage=e=>onMsg(e.data);
  ws.onclose=()=>{ document.getElementById('st').textContent='disconnected'; setTimeout(connect,1000); };
}
renderProtos(); renderParams(); connect();
</script></body></html>
)HTML";
