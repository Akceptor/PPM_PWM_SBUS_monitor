#include "Waveform.h"

static uint16_t clamp16(uint32_t v) {
  return v > 65535 ? 65535 : (uint16_t)v;
}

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

  // Find the longest segment (sync candidate) and the shortest.
  uint32_t maxDur = 0;
  uint32_t minDur = 0xFFFFFFFF;
  for (int i = 0; i < segN; i++) {
    if (segDur[i] > maxDur) maxDur = segDur[i];
    if (segDur[i] < minDur) minDur = segDur[i];
  }

  // "Typical" = average of the shorter half (excludes the sync gap).
  uint64_t sum = 0; int cnt = 0;
  for (int i = 0; i < segN; i++) {
    if (segDur[i] < maxDur / 2) { sum += segDur[i]; cnt++; }
  }
  uint32_t typical = cnt ? (uint32_t)(sum / cnt) : minDur;

  // PPM has one long sync gap far larger than the typical pulse separation.
  bool looksPPM = (maxDur > 2500) && (maxDur > typical * 3) && (segN >= 6);

  if (looksPPM) {
    r.type = PPM;
    r.sync_us = clamp16(maxDur);
    // Find two consecutive sync gaps to measure one full frame & channel count.
    int firstSync = -1, secondSync = -1;
    for (int i = 0; i < segN; i++) {
      if (segDur[i] > maxDur / 2) {
        if (firstSync < 0) firstSync = i;
        else if (secondSync < 0) { secondSync = i; break; }
      }
    }
    if (firstSync >= 0 && secondSync > firstSync) {
      uint32_t frameUs = e[secondSync].t - e[firstSync].t;
      r.frame_ms = frameUs / 1000.0f;
      // The stop-pulse level is the level of the first segment after the sync.
      uint8_t pulseLvl = segLvl[firstSync + 1];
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
      r.pulse_us = pulseCnt ? clamp16(pulseSum / pulseCnt) : 0;
      r.valid = (ch > 0);
    }
  } else {
    // PWM: one pulse per period.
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
    r.pulse_us = clamp16(activeHigh ? avgHigh : avgLow);
    uint32_t period = avgHigh + avgLow;
    r.freq_hz = period ? 1000000.0f / period : 0;
    r.valid = (period > 0);
  }

  return r;
}
