#include "PPM_PWM.h"
#include "Globals.h"
#include "soc/gpio_struct.h"

volatile uint8_t current_channel = 0;
volatile unsigned long last_rising_time = 0;

void IRAM_ATTR handleInterrupt() {
  uint32_t now = micros();
  uint32_t duration = now - last_edge_time;
  last_edge_time = now;

  bool pinState = GPIO.in & (1 << SIGNAL_PIN);
  signal_detected = true;

  // Capture edge for waveform / detect (PWM & PPM only).
  // Critical section so a cross-core reader (detectSignal on the async task)
  // never copies a torn buffer. This is ~4 stores; negligible ISR overhead.
  portENTER_CRITICAL_ISR(&edge_mux);
  uint16_t h = edge_head;
  edge_buffer[h].t = now;
  edge_buffer[h].level = pinState ? 1 : 0;
  edge_head = (h + 1) % EDGE_BUFFER_SIZE;
  edge_total++;
  portEXIT_CRITICAL_ISR(&edge_mux);

  bool isStartEdge = (active_type == PPM && !ppm_is_positive) ? !pinState : pinState;

  if (isStartEdge) { 
    if (duration > 2500) {
      current_channel = 0;
    } else {
      if (active_type == PPM && current_channel < ppm_channels && last_rising_time > 0) {
        channels[current_channel] = now - last_rising_time;
        current_channel++;
      }
    }

    if (last_rising_time > 0) {
      last_cycle_time = now - last_rising_time;
    }
    last_rising_time = now;
  } else { // Ending edge of pulse
    last_high_duration = duration;
    if (active_type == PWM) {
      channels[0] = duration;
    }
  }
}