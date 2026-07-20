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
