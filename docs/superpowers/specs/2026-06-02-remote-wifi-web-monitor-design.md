# Design: "Remote" WiFi + Web Monitor

Date: 2026-06-02
Status: Approved (pending spec review)

## Summary

Add a new **Remote** mode to the ESP32 RC signal monitor. Selecting it starts a
WiFi SoftAP and serves a single-page web interface at `http://10.0.0.1`. From the
browser the user selects the protocol and parameters, starts/stops monitoring, and
views live data — replacing the tiny OLED for data display. For PPM/PWM the browser
also draws the signal waveform and offers a **Detect** action that auto-determines
the signal's parameters.

## Goals

- Drive protocol selection, parameters, and start/stop entirely from the browser.
- Stream live channel values, packet rate, and PWM frequency/width to the browser.
- Draw the PPM/PWM waveform in the browser (square-wave plot of one captured frame).
- "Detect" for PPM/PWM: auto-determine PWM-vs-PPM, PPM channel count,
  frame period / PWM frequency, and polarity + pulse/sync width.

## Non-Goals

- No password-protected AP, no captive portal, no mDNS (open AP, fixed IP).
- No rolling-oscilloscope streaming (auto-refresh snapshots only).
- No auto-detect for SBUS/CRSF (Detect is scoped to PPM/PWM only).
- No changes to the existing on-device OLED workflow for non-Remote modes.

## Decisions (from brainstorming)

| Topic | Decision |
|-------|----------|
| Mode model | Remote **replaces the UI**: one mode at a time; OLED shows only connection info while active. |
| Web stack | **ESPAsyncWebServer + AsyncTCP** with a **WebSocket** for live data and commands. |
| Detect scope | All four: PWM-vs-PPM, PPM channel count, frame/frequency, polarity + width. |
| Waveform mode | **Auto-refresh snapshots** — capture one full frame, redraw ~2–5×/sec. |
| AP | **Open** network, SSID `RC-Monitor`, IP `10.0.0.1`. |
| Waveform buffer | **256 edges**. |

## Architecture

### Mode integration
- Add `REMOTE` to the `SignalType` enum and include it in the menu cycle after `CRSF`.
- Add `extern bool remote_mode;` to globals (default `false`).
- Selecting `REMOTE` + long-press enters Remote mode: start SoftAP + web server,
  set `remote_mode = true`. No protocol runs until the browser starts one.
- A button press on the device while `remote_mode` is true exits Remote mode:
  stop the running protocol (`stopAllProtocols()`), stop the web server, stop the AP,
  clear `remote_mode`, return to `SELECT_TYPE`.

### Reuse of the existing protocol engine
The web layer does **not** re-implement decoding. Browser commands mutate the same
`selected_type` and parameter globals (`crsf_baud`, `sbus_inverted`, `ppm_channels`,
`ppm_frame_ms`, `ppm_stop_us`, `ppm_is_positive`, etc.) and call the existing
`startSelectedProtocol()` / `stopAllProtocols()`. The device then streams the same
globals (`channels[]`, `last_high_duration`, `last_cycle_time`, `signal_detected`,
`sbus_valid_frame_count`, `crsf_valid_frame_count`) to the browser.

### Web stack & data flow
- Libraries: **ESPAsyncWebServer** + **AsyncTCP**.
- `GET /` serves one HTML page (CSS + JS inline) stored in PROGMEM.
- WebSocket `/ws`:
  - **Browser → device** JSON commands:
    - `{cmd:"select", type:"PPM"}`
    - `{cmd:"setParam", key:"baud", value:420000}` (key ∈ baud, invert, channels,
      frame_ms, stop_us, polarity)
    - `{cmd:"start"}` / `{cmd:"stop"}`
    - `{cmd:"detect"}` (PPM/PWM only)
  - **Device → browser** JSON status pushed ~5–10×/sec:
    - active type, running flag, signal-present flag
    - `channels[]` (count depends on protocol), packet rate (pkt/s)
    - PWM: frequency (Hz) + pulse width (µs)
  - **Device → browser** waveform snapshot (PWM/PPM), a few times/sec:
    - array of edge entries `{t: <µs relative to frame start>, level: 0|1}` for one
      captured frame, plus the detected/configured params used to label the panel.

### Waveform capture
- A ring buffer (256 entries) of `{uint32_t t_micros; uint8_t level;}` filled inside
  the existing `handleInterrupt()` ISR (PWM/PPM only) — record `micros()` and the pin
  level on every edge. Keep ISR work minimal (store-and-return).
- A worker called from `loop()` (only when `remote_mode` and active type is PWM/PPM)
  extracts the most recent complete frame:
  - **PPM**: from one sync gap to the next sync gap (longest gap = sync).
  - **PWM**: a few complete cycles.
  - Converts absolute timestamps to frame-relative, throttles to the snapshot rate,
    and ships over the WebSocket.

### Detect (PPM/PWM)
A `detectSignal()` function analyzes the edge ring buffer and returns a struct:
- Compute the list of high durations and gap durations across the buffer.
- **PWM vs PPM**: PPM has one long gap (sync) per period and a repeating burst of
  short pulses; PWM has a single consistent pulse per period and no long sync gap.
- **PPM channel count**: number of pulses between two consecutive sync gaps.
- **Frame / frequency**: PPM frame = sync-to-sync period; PWM frequency = 1 / pulse period.
- **Polarity + width**: pulse direction (which level is the active pulse),
  PPM sync-gap length, PWM pulse width.
- Result is applied to the parameter globals and pushed to the browser so the fields
  populate; the user then presses Start.

### OLED in Remote mode
While `remote_mode` is true the display loop renders a dedicated screen:
- Title "REMOTE"
- SSID: `RC-Monitor`
- `http://10.0.0.1`
- `Clients: <n>`
- Hint: "Press button to exit"

## Files

New:
- `Remote.h` / `Remote.cpp` — SoftAP setup, AsyncWebServer + WebSocket, JSON command
  parsing, status/waveform serialization, embedded HTML page, `remoteBegin()`,
  `remoteEnd()`, `remoteLoop()`.
- `Waveform.h` / `Waveform.cpp` — edge ring buffer, frame extraction, `detectSignal()`.

Modified:
- `Globals.h` / `Globals.cpp` — add `REMOTE` enum value, `remote_mode` flag, edge
  buffer externs.
- `PPM_PWM.cpp` — ISR records edges into the ring buffer.
- `PPM_PWM_SBUS_monitor.ino` — menu wiring for `REMOTE`, enter/exit handling, OLED
  connection screen, call `remoteLoop()` from `loop()`.

## Error handling

- WebSocket: ignore malformed/unknown commands; tolerate client disconnect/reconnect
  (broadcast to all connected clients).
- `setParam` validates against the existing allowed ranges/options before applying.
- `detect` with no/invalid signal returns a "no signal / undetermined" result rather
  than applying garbage params.
- Waveform worker skips emission when no complete frame is available.
- Entering Remote mode always starts from a stopped protocol state.

## Testing

Hardware-in-the-loop (no host test harness exists for this Arduino project):
- AP appears as `RC-Monitor`; phone/laptop connects; `http://10.0.0.1` loads.
- Select each protocol from the browser, set params, Start → channel bars / PWM
  freq+width update live; pkt/s increments for SBUS/CRSF.
- PWM/PPM: waveform panel draws and auto-refreshes; shape matches the signal.
- Detect on a known PPM source reports correct channel count, frame, polarity; on a
  PWM servo reports PWM with correct frequency/width.
- Button on device exits Remote mode and returns to the OLED menu.
- Verify normal (non-Remote) OLED operation is unchanged.

## Open defaults (accepted)

- Open AP, SSID `RC-Monitor`, IP `10.0.0.1`.
- 256-edge waveform buffer.
