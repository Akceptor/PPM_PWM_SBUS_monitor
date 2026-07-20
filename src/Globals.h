#ifndef GLOBALS_H
#define GLOBALS_H

#include <Arduino.h>

#define SIGNAL_PIN 18
#define BUTTON_PIN 0
#define LONG_PRESS_MS 1500

enum SignalType {
  NONE,
  PWM,
  PPM,
  SBUS,
  CRSF,
  REMOTE
};

extern SignalType active_type;
extern SignalType selected_type;

extern bool sbus_inverted;
extern bool crsf_inverted;
extern uint32_t crsf_baud;
extern uint16_t ppm_frame_ms;
extern uint8_t ppm_channels;
extern uint16_t ppm_stop_us;
extern bool ppm_is_positive;

extern volatile uint16_t channels[16];
extern volatile bool signal_detected;
extern volatile uint32_t last_edge_time;
extern volatile uint32_t last_high_duration;
extern volatile uint32_t last_cycle_time;
extern volatile uint32_t sbus_valid_frame_count;
extern volatile uint32_t crsf_valid_frame_count;
extern bool serial_active;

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
extern portMUX_TYPE edge_mux;          // guards edge_buffer against torn cross-core reads

extern HardwareSerial SerialRX;
#endif