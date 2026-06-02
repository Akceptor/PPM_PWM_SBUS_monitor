# Remote WiFi Web Monitor Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a "Remote" mode that starts a WiFi SoftAP at 10.0.0.1 and serves a web UI to select protocol/params, view live channel data, draw the PPM/PWM waveform, and auto-detect PPM/PWM parameters.

**Architecture:** Remote mode reuses the existing protocol engine (`startSelectedProtocol`/`stopAllProtocols` + global state). A new async web layer (ESPAsyncWebServer + WebSocket) drives those globals from the browser and streams live status + waveform snapshots back. A new edge ring buffer (filled in the existing PWM/PPM ISR) backs both the waveform plot and the detect algorithm.

**Tech Stack:** ESP32 Arduino, Adafruit SSD1306, ESPAsyncWebServer, AsyncTCP, ArduinoJson.

**Verification note:** No automated test harness exists for this Arduino project. Each task is verified by (a) compiling in the Arduino IDE for "ESP32 Dev Module" with 0 errors, and (b) the hardware checks noted in the task. The implementing agent writes the code and commits; the user performs the IDE compile + hardware verification at the checkpoints.

**Dependencies to install (Arduino IDE Library Manager):** `ESP Async WebServer` (ESP32Async fork), `AsyncTCP` (ESP32Async fork), `ArduinoJson`.

---

## File Structure

New:
- `Waveform.h` / `Waveform.cpp` — edge ring buffer access, `snapshotEdges()`, `detectSignal()`.
- `Remote.h` / `Remote.cpp` — SoftAP + AsyncWebServer + WebSocket, JSON command handling, status/waveform serialization, embedded HTML page.

Modified:
- `Globals.h` / `Globals.cpp` — `REMOTE` enum value, `remote_mode` flag, edge-buffer storage + externs.
- `PPM_PWM.cpp` — ISR records edges into the ring buffer.
- `PPM_PWM_SBUS_monitor.ino` — menu wiring for REMOTE, enter/exit handling, OLED connection screen, `remoteLoop()` call.

---

## Task 1: Globals — REMOTE enum, remote_mode, edge buffer

**Files:**
- Modify: `Globals.h`
- Modify: `Globals.cpp`

- [ ] **Step 1: Add enum value, flag, edge buffer types/externs to `Globals.h`**

In the `SignalType` enum, add `REMOTE` after `CRSF`:

```cpp
enum SignalType {
  NONE,
  PWM,
  PPM,
  SBUS,
  CRSF,
  REMOTE
};
```

Add below the existing externs (before `extern HardwareSerial SerialRX;`):

```cpp
extern bool remote_mode;

// Edge ring buffer for waveform display + PPM/PWM auto-detect
#define EDGE_BUFFER_SIZE 256
struct EdgeSample {
  uint32_t t;     // micros() timestamp of the edge
  uint8_t level;  // pin level AFTER the edge (1 = high)
};
extern volatile EdgeSample edge_buffer[EDGE_BUFFER_SIZE];
extern volatile uint16_t edge_head;    // next write index
extern volatile uint32_t edge_total;   // total edges ever recorded
```

- [ ] **Step 2: Define them in `Globals.cpp`**

Add after `bool serial_active = false;`:

```cpp
bool remote_mode = false;

volatile EdgeSample edge_buffer[EDGE_BUFFER_SIZE] = {};
volatile uint16_t edge_head = 0;
volatile uint32_t edge_total = 0;
```

- [ ] **Step 3: Verify compile**

Arduino IDE → Verify (ESP32 Dev Module). Expected: 0 errors. (REMOTE enum is unused so far — fine.)

- [ ] **Step 4: Commit**

```bash
git add Globals.h Globals.cpp
git commit -m "Add REMOTE mode flag and edge ring buffer to globals"
```

---

## Task 2: ISR records edges

**Files:**
- Modify: `PPM_PWM.cpp`

- [ ] **Step 1: Record each edge in `handleInterrupt()`**

In `PPM_PWM.cpp`, `handleInterrupt()` already computes `now` and `bool pinState`. Immediately after `signal_detected = true;`, add:

```cpp
  // Capture edge for waveform / detect (PWM & PPM only)
  uint16_t h = edge_head;
  edge_buffer[h].t = now;
  edge_buffer[h].level = pinState ? 1 : 0;
  edge_head = (h + 1) % EDGE_BUFFER_SIZE;
  edge_total++;
```

- [ ] **Step 2: Verify compile**

Arduino IDE → Verify. Expected: 0 errors.

- [ ] **Step 3: Commit**

```bash
git add PPM_PWM.cpp
git commit -m "Record signal edges into ring buffer in ISR"
```

---

## Task 3: Waveform snapshot + detect

**Files:**
- Create: `Waveform.h`
- Create: `Waveform.cpp`

- [ ] **Step 1: Create `Waveform.h`**

```cpp
#ifndef WAVEFORM_H
#define WAVEFORM_H

#include "Globals.h"

// Detected/measured signal parameters.
struct DetectResult {
  bool valid;          // true if a coherent signal was found
  SignalType type;     // PWM or PPM (NONE if undetermined)
  uint8_t channels;    // PPM channel count (0 for PWM)
  float frame_ms;      // PPM frame period (0 for PWM)
  float freq_hz;       // PWM frequency (0 for PPM)
  bool positive;       // true = active pulses are HIGH
  uint16_t pulse_us;   // PWM pulse width / PPM stop-pulse width
  uint16_t sync_us;    // PPM sync-gap length (0 for PWM)
};

// Copy the ring buffer oldest->newest into dst. Returns number of samples.
int snapshotEdges(EdgeSample *dst, int maxLen);

// Analyze the ring buffer and return detected PPM/PWM parameters.
DetectResult detectSignal();

#endif
```

- [ ] **Step 2: Create `Waveform.cpp`**

```cpp
#include "Waveform.h"

int snapshotEdges(EdgeSample *dst, int maxLen) {
  // Take a coherent copy of the volatile ring buffer.
  uint32_t total = edge_total;
  uint16_t head = edge_head;
  int count = (total < (uint32_t)EDGE_BUFFER_SIZE) ? (int)total : EDGE_BUFFER_SIZE;
  if (count > maxLen) count = maxLen;
  // Oldest sample index when buffer is full is `head`; otherwise 0.
  int start = (total < (uint32_t)EDGE_BUFFER_SIZE) ? 0 : head;
  for (int i = 0; i < count; i++) {
    int idx = (start + i) % EDGE_BUFFER_SIZE;
    dst[i].t = edge_buffer[idx].t;
    dst[i].level = edge_buffer[idx].level;
  }
  return count;
}

DetectResult detectSignal() {
  DetectResult r = {};
  r.valid = false;
  r.type = NONE;

  EdgeSample e[EDGE_BUFFER_SIZE];
  int n = snapshotEdges(e, EDGE_BUFFER_SIZE);
  if (n < 6) return r; // not enough edges

  // Build segments: level held between edge i and i+1, with duration in us.
  // Segment level = level AFTER edge i (i.e. e[i].level).
  int segN = n - 1;
  uint32_t segDur[EDGE_BUFFER_SIZE];
  uint8_t segLvl[EDGE_BUFFER_SIZE];
  for (int i = 0; i < segN; i++) {
    segDur[i] = e[i + 1].t - e[i].t;
    segLvl[i] = e[i].level;
  }

  // Find the longest segment (sync candidate) and a median-ish short duration.
  uint32_t maxDur = 0; int maxIdx = -1;
  uint32_t minDur = 0xFFFFFFFF;
  for (int i = 0; i < segN; i++) {
    if (segDur[i] > maxDur) { maxDur = segDur[i]; maxIdx = i; }
    if (segDur[i] < minDur) minDur = segDur[i];
  }

  // Heuristic: PPM has one long sync gap that is much larger than the typical
  // (short) pulse separation. PWM does not.
  // Compute average of the shorter half of segments as the "typical" duration.
  uint64_t sum = 0; int cnt = 0;
  for (int i = 0; i < segN; i++) {
    if (segDur[i] < maxDur / 2) { sum += segDur[i]; cnt++; }
  }
  uint32_t typical = cnt ? (uint32_t)(sum / cnt) : minDur;

  bool looksPPM = (maxDur > 2500) && (maxDur > typical * 3) && (segN >= 6);

  if (looksPPM) {
    r.type = PPM;
    r.sync_us = (uint16_t)min<uint32_t>(maxDur, 65535);
    // Find two consecutive sync gaps to measure one full frame & channel count.
    // Sync segments are those > maxDur/2.
    int firstSync = -1, secondSync = -1;
    for (int i = 0; i < segN; i++) {
      if (segDur[i] > maxDur / 2) {
        if (firstSync < 0) firstSync = i;
        else if (secondSync < 0) { secondSync = i; break; }
      }
    }
    if (firstSync >= 0 && secondSync > firstSync) {
      // Frame period = sync edge to next sync edge.
      uint32_t frameUs = e[secondSync].t - e[firstSync].t;
      r.frame_ms = frameUs / 1000.0f;
      // Channels = number of stop pulses between the two syncs.
      // A "stop pulse" is a short segment whose level == active level.
      // Active (stop-pulse) level is the level of short segments right after sync.
      uint8_t pulseLvl = segLvl[(firstSync + 1) % segN];
      int ch = 0;
      uint32_t pulseSum = 0; int pulseCnt = 0;
      for (int i = firstSync + 1; i < secondSync; i++) {
        if (segLvl[i] == pulseLvl && segDur[i] < maxDur / 2) {
          ch++;
          pulseSum += segDur[i];
          pulseCnt++;
        }
      }
      r.channels = (uint8_t)ch;
      r.positive = (pulseLvl == 1);
      r.pulse_us = pulseCnt ? (uint16_t)(pulseSum / pulseCnt) : 0;
      r.valid = (ch > 0);
    }
  } else {
    // PWM: one pulse per period. Period = time between consecutive rising edges
    // of the active level. Determine active level as the shorter-duty level.
    uint64_t sumHigh = 0, sumLow = 0; int nHigh = 0, nLow = 0;
    for (int i = 0; i < segN; i++) {
      if (segLvl[i] == 1) { sumHigh += segDur[i]; nHigh++; }
      else { sumLow += segDur[i]; nLow++; }
    }
    if (nHigh == 0 || nLow == 0) return r; // not a toggling signal
    uint32_t avgHigh = (uint32_t)(sumHigh / nHigh);
    uint32_t avgLow = (uint32_t)(sumLow / nLow);
    // Active pulse = the shorter-duration level (servo pulses are short highs).
    bool activeHigh = avgHigh <= avgLow;
    r.type = PWM;
    r.positive = activeHigh;
    r.pulse_us = (uint16_t)min<uint32_t>(activeHigh ? avgHigh : avgLow, 65535);
    uint32_t period = avgHigh + avgLow;
    r.freq_hz = period ? 1000000.0f / period : 0;
    r.valid = (period > 0);
  }

  return r;
}
```

- [ ] **Step 3: Verify compile**

Arduino IDE → Verify. Expected: 0 errors. (Functions unused so far is fine.)

- [ ] **Step 4: Commit**

```bash
git add Waveform.h Waveform.cpp
git commit -m "Add waveform snapshot and PPM/PWM detect algorithm"
```

---

## Task 4: Remote web layer (AP + server + WebSocket + page)

**Files:**
- Create: `Remote.h`
- Create: `Remote.cpp`

- [ ] **Step 1: Create `Remote.h`**

```cpp
#ifndef REMOTE_H
#define REMOTE_H

#include <Arduino.h>

void remoteBegin();      // start SoftAP + web server
void remoteEnd();        // stop server + AP
void remoteLoop();       // call from loop(): broadcast status/waveform
int  remoteClientCount();

#endif
```

- [ ] **Step 2: Create `Remote.cpp` — part A: AP, server, command handling**

```cpp
#include "Remote.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "Globals.h"
#include "Waveform.h"

// Provided by the .ino:
extern void startSelectedProtocol();
extern void stopAllProtocols();
extern const char* getTypeName(SignalType type);

static const char* AP_SSID = "RC-Monitor";
static const IPAddress AP_IP(10, 0, 0, 1);
static const IPAddress AP_GW(10, 0, 0, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

extern const char REMOTE_PAGE[] PROGMEM; // defined in part C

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

static void sendDetect(AsyncWebSocketClient *client) {
  DetectResult d = detectSignal();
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
    if (d.type == PPM) { ppm_stop_us = d.pulse_us; }
  }
  char buf[256];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  if (client) client->text(buf, len);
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
    startSelectedProtocol();   // sets active_type, leaves remote_mode untouched
  } else if (!strcmp(cmd, "stop")) {
    // Stop the protocol but stay in remote mode.
    SerialRX.end();
    detachInterrupt(digitalPinToInterrupt(SIGNAL_PIN));
    serial_active = false;
    active_type = NONE;
    signal_detected = false;
    for (int i = 0; i < 16; i++) channels[i] = 0;
  } else if (!strcmp(cmd, "detect")) {
    sendDetect(client);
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
```

- [ ] **Step 3: Create `Remote.cpp` — part B: status + waveform broadcast (append to same file)**

```cpp
static String statusJson() {
  StaticJsonDocument<1024> doc;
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
  String out;
  serializeJson(doc, out);
  return out;
}

static String waveformJson() {
  EdgeSample e[EDGE_BUFFER_SIZE];
  int n = snapshotEdges(e, EDGE_BUFFER_SIZE);
  StaticJsonDocument<4096> doc;
  doc["t"] = "wave";
  JsonArray ts = doc.createNestedArray("t_us");
  JsonArray lv = doc.createNestedArray("lvl");
  if (n > 1) {
    uint32_t base = e[0].t;
    for (int i = 0; i < n; i++) {
      ts.add(e[i].t - base);
      lv.add(e[i].level);
    }
  }
  String out;
  serializeJson(doc, out);
  return out;
}

void remoteLoop() {
  ws.cleanupClients();
  if (ws.count() == 0) return;

  static uint32_t lastStatus = 0;
  static uint32_t lastWave = 0;
  uint32_t nowMs = millis();

  if (nowMs - lastStatus >= 150) {
    lastStatus = nowMs;
    ws.textAll(statusJson());
  }
  if ((active_type == PWM || active_type == PPM) && nowMs - lastWave >= 250) {
    lastWave = nowMs;
    ws.textAll(waveformJson());
  }
}
```

- [ ] **Step 4: Create `Remote.cpp` — part C: embedded HTML page (append to same file)**

```cpp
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
canvas{width:100%;height:120px;background:#11131a;border-radius:6px;display:block}
.det{font-size:12px;color:#ebcb8b;margin-bottom:6px}
.hidden{display:none}
</style></head><body>
<div class="bar"><b>RC Signal Monitor</b><span class="status" id="st">connecting…</span></div>

<div class="sec">
  <div class="lbl">Protocol</div>
  <div class="protos" id="protos">
    <span class="proto" data-t="PWM">PWM</span>
    <span class="proto" data-t="PPM">PPM</span>
    <span class="proto" data-t="SBUS">SBUS</span>
    <span class="proto" data-t="CRSF">CRSF</span>
    <span class="proto detect" id="detectBtn">⚡ Detect</span>
  </div>
  <div class="params" id="params"></div>
</div>

<div class="sec">
  <div class="lbl">Channels · <span id="pkt">0</span> pkt/s</div>
  <div id="bars"></div>
  <div id="pwmInfo" class="hidden" style="font-size:13px;margin-top:6px"></div>
</div>

<div class="sec" id="waveSec">
  <div class="lbl">Waveform (PPM/PWM)</div>
  <div class="det" id="detInfo"></div>
  <canvas id="wave" width="600" height="120"></canvas>
</div>

<script>
let sel="CRSF", running=false, ws, lastPkt=0, lastPktT=0;
function send(o){ if(ws&&ws.readyState==1) ws.send(JSON.stringify(o)); }

function renderProtos(){
  document.querySelectorAll('.proto[data-t]').forEach(p=>{
    p.classList.toggle('sel', p.dataset.t==sel);
    p.onclick=()=>{ sel=p.dataset.t; send({cmd:'select',type:sel}); renderProtos(); renderParams(); };
  });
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
  b.textContent=running?'Stop ■':'Start ▶';
  b.onclick=()=>{ if(running){send({cmd:'stop'});} else {pushParams(); send({cmd:'start'});} };
  c.appendChild(b);
  // wire param change handlers
  const baud=document.getElementById('p_baud'); if(baud) baud.onchange=()=>send({cmd:'setParam',key:'baud',value:+baud.value});
  const inv=document.getElementById('p_inv'); if(inv) inv.onchange=()=>send({cmd:'setParam',key:'invert',value:inv.checked?1:0});
  const ch=document.getElementById('p_ch'); if(ch) ch.onchange=()=>send({cmd:'setParam',key:'channels',value:+ch.value});
  const pol=document.getElementById('p_pol'); if(pol) pol.onchange=()=>send({cmd:'setParam',key:'polarity',value:+pol.value});
  document.getElementById('waveSec').classList.toggle('hidden', !(sel=='PWM'||sel=='PPM'));
}
function pushParams(){
  const baud=document.getElementById('p_baud'); if(baud) send({cmd:'setParam',key:'baud',value:+baud.value});
  const inv=document.getElementById('p_inv'); if(inv) send({cmd:'setParam',key:'invert',value:inv.checked?1:0});
  const ch=document.getElementById('p_ch'); if(ch) send({cmd:'setParam',key:'channels',value:+ch.value});
  const pol=document.getElementById('p_pol'); if(pol) send({cmd:'setParam',key:'polarity',value:+pol.value});
}
document.getElementById('detectBtn').onclick=()=>send({cmd:'detect'});

function renderBars(arr){
  const c=document.getElementById('bars');
  if(c.children.length!=arr.length){
    c.innerHTML='';
    arr.forEach((_,i)=>{ const d=document.createElement('div'); d.className='row';
      d.innerHTML=`<span class="n">C${i+1}</span><div class="track"><div class="fill"></div></div><span class="val"></span>`;
      c.appendChild(d); });
  }
  arr.forEach((v,i)=>{ const r=c.children[i];
    const pct=Math.max(0,Math.min(100,((v-988)/(2012-988))*100));
    r.querySelector('.fill').style.width=pct+'%'; r.querySelector('.val').textContent=v; });
}
function drawWave(t_us,lvl){
  const cv=document.getElementById('wave'), x=cv.getContext('2d');
  x.clearRect(0,0,cv.width,cv.height); if(t_us.length<2) return;
  const span=t_us[t_us.length-1]||1, sx=cv.width/span, hi=20, lo=100;
  x.strokeStyle='#ebcb8b'; x.lineWidth=2; x.beginPath();
  let py=lvl[0]?hi:lo; x.moveTo(0,py);
  for(let i=0;i<t_us.length;i++){ const px=t_us[i]*sx; const y=lvl[i]?hi:lo;
    x.lineTo(px,py); x.lineTo(px,y); py=y; }
  x.stroke();
}
function onMsg(m){
  const d=JSON.parse(m);
  if(d.t=='status'){
    running=d.running;
    document.getElementById('st').textContent=(d.signal?'● ':'○ ')+d.active+(d.running?' active':' idle');
    // pkt/s
    const now=performance.now();
    if(lastPktT){ const dt=(now-lastPktT)/1000; const rate=Math.max(0,Math.round((d.pkt-lastPkt)/dt)); document.getElementById('pkt').textContent=rate; }
    lastPkt=d.pkt; lastPktT=now;
    renderBars(d.ch||[]);
    const pi=document.getElementById('pwmInfo');
    if(d.active=='PWM'){ pi.classList.remove('hidden'); pi.textContent=`Freq: ${(d.freq||0).toFixed(1)} Hz · Width: ${d.width||0} us`; }
    else pi.classList.add('hidden');
    renderParams();
  } else if(d.t=='wave'){
    drawWave(d.t_us||[], d.lvl||[]);
  } else if(d.t=='detect'){
    const di=document.getElementById('detInfo');
    if(!d.valid){ di.textContent='Detect: no signal / undetermined'; return; }
    if(d.type=='PPM'){ di.textContent=`Detected PPM · ${d.channels}ch · ${d.frame_ms.toFixed(1)}ms · sync ${d.sync_us}us · ${d.positive?'+':'-'}pol`; sel='PPM'; }
    else { di.textContent=`Detected PWM · ${d.freq_hz.toFixed(1)}Hz · width ${d.pulse_us}us · ${d.positive?'+':'-'}pol`; sel='PWM'; }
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
```

- [ ] **Step 5: Verify compile**

Arduino IDE → Verify. Expected: 0 errors. Requires the three libraries installed. (The `.ino` does not yet call these functions — linker may warn about unused; that's fine.)

- [ ] **Step 6: Commit**

```bash
git add Remote.h Remote.cpp
git commit -m "Add Remote web layer: AP, WebSocket, status/waveform stream, page"
```

---

## Task 5: Wire REMOTE into the .ino (menu, enter/exit, OLED, loop)

**Files:**
- Modify: `PPM_PWM_SBUS_monitor.ino`

- [ ] **Step 1: Include the Remote header**

At the top of `PPM_PWM_SBUS_monitor.ino`, after `#include "CRSF.h"`:

```cpp
#include "Remote.h"
```

- [ ] **Step 2: Make `getTypeName` handle REMOTE and include it in the cycle**

In `getTypeName()`, add before `default`:

```cpp
    case REMOTE: return "REMOTE";
```

In `cycleSelection()`, change the wrap target so REMOTE is included:

```cpp
void cycleSelection() {
  int next = (int)selected_type + 1;
  if (next > (int)REMOTE) next = 1;
  selected_type = (SignalType)next;
}
```

- [ ] **Step 3: Enter Remote mode from the menu**

In `handleLongPress()`, in the `menuState == SELECT_TYPE` branch, handle REMOTE (PWM still starts immediately, REMOTE starts remote mode, others go to config):

```cpp
  if (menuState == SELECT_TYPE) {
    if (selected_type == PWM) startSelectedProtocol();
    else if (selected_type == REMOTE) {
      stopAllProtocols();
      remote_mode = true;
      remoteBegin();
    }
    else menuState = CONFIG_SUB1;
  } else if (menuState == CONFIG_SUB1) {
```

- [ ] **Step 4: Exit Remote mode on button press**

In `loop()`, the button-release block currently calls `stopAllProtocols()` when `active_type != NONE`. Replace that block so a press while in remote mode exits remote mode:

Find:

```cpp
    if (duration > LONG_PRESS_MS) {
      if (active_type == NONE) handleLongPress();
      else stopAllProtocols();
    } else if (duration > 50) {
      if (active_type == NONE) handleShortPress();
      else stopAllProtocols();
    }
```

Replace with:

```cpp
    if (remote_mode) {
      // Any press exits remote mode.
      if (duration > 50) {
        stopAllProtocols();   // also resets menuState to SELECT_TYPE
        remoteEnd();
        remote_mode = false;
      }
    } else if (duration > LONG_PRESS_MS) {
      if (active_type == NONE) handleLongPress();
      else stopAllProtocols();
    } else if (duration > 50) {
      if (active_type == NONE) handleShortPress();
      else stopAllProtocols();
    }
```

- [ ] **Step 5: Service the web layer + render the OLED connection screen**

In `loop()`, after the existing `if (serial_active) { ... }` decode block, add:

```cpp
  if (remote_mode) {
    remoteLoop();
  }
```

In the display section, branch on `remote_mode` first. Find the start of the periodic display block:

```cpp
    display.clearDisplay();
    display.setCursor(0, 0);

    if (active_type == NONE) {
```

Change the `if (active_type == NONE) {` to handle remote mode before the menu. Replace that single line with:

```cpp
    if (remote_mode) {
      display.println("REMOTE MODE");
      display.println("----------------");
      display.println("SSID: RC-Monitor");
      display.println("http://10.0.0.1");
      display.print("Clients: ");
      display.println(remoteClientCount());
      display.setCursor(0, 56);
      display.println("Press: exit");
    } else if (active_type == NONE) {
```

(The existing menu and active-data branches that follow remain unchanged; the long-press progress bar at the end still works.)

- [ ] **Step 6: Verify compile**

Arduino IDE → Verify (ESP32 Dev Module). Expected: 0 errors.

- [ ] **Step 7: Hardware verification**

1. Flash. From the menu, short-press to cycle to `REMOTE`, long-press to enter.
2. OLED shows "REMOTE MODE / SSID: RC-Monitor / http://10.0.0.1 / Clients: 0".
3. Connect phone/laptop to `RC-Monitor`; open `http://10.0.0.1`. OLED `Clients:` increments.
4. Select CRSF/SBUS/PPM, set params, Start → channel bars update; pkt/s increments for CRSF/SBUS.
5. Select PWM or PPM with a live signal → waveform panel draws and auto-refreshes; press ⚡ Detect → detected params shown and fields populated.
6. Press the device button → returns to the OLED menu; AP disappears.
7. Confirm a normal protocol (e.g. CRSF) still works from the OLED menu (non-remote path unchanged).

- [ ] **Step 8: Commit**

```bash
git add PPM_PWM_SBUS_monitor.ino
git commit -m "Wire REMOTE mode into menu, loop, and OLED"
```

---

## Self-Review Notes

- **Spec coverage:** Mode integration (Task 1,5), engine reuse (Task 4 handleCommand/start/stop), async+WebSocket (Task 4), live status incl. PWM freq/width + pkt/s (Task 4 status), waveform capture + auto-refresh snapshots (Task 2,3,4), detect all four params (Task 3 + Task 4 sendDetect + page), OLED connection screen (Task 5), open AP `RC-Monitor` @ 10.0.0.1 (Task 4), 256-edge buffer (Task 1). All covered.
- **Dependency note:** ArduinoJson added beyond the spec's two libs (used for robust command parsing + serialization); noted in header.
- **`ppm_frame_ms` units:** stored as tenths of ms in the existing code (default 225 = 22.5ms); the page does not expose frame editing, and detect reports frame in ms for display only — no unit mismatch in applied params.
- **Type consistency:** `DetectResult` fields used identically in Waveform.cpp and Remote.cpp; `snapshotEdges`/`detectSignal` signatures match between header and callers.
