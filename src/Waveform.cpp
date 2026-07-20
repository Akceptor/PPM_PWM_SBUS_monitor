#include "Waveform.h"

#define PPM_SYNC_US 2500   // matches the ISR decoder's sync threshold

static uint16_t clamp16(uint32_t v) {
  return v > 65535 ? 65535 : (uint16_t)v;
}

int snapshotEdges(EdgeSample *dst, int maxLen) {
  // Coherent copy: hold the same spinlock the ISR uses so we never splice
  // two frames together (which would corrupt timestamps -> bad detection).
  portENTER_CRITICAL(&edge_mux);
  uint32_t total = edge_total;
  uint16_t head = edge_head;
  int count = (total < (uint32_t)EDGE_BUFFER_SIZE) ? (int)total : EDGE_BUFFER_SIZE;
  if (count > maxLen) count = maxLen;
  int start = (total < (uint32_t)EDGE_BUFFER_SIZE) ? 0 : head;
  for (int i = 0; i < count; i++) {
    int idx = (start + i) % EDGE_BUFFER_SIZE;
    dst[i].t = edge_buffer[idx].t;
    dst[i].level = edge_buffer[idx].level;
  }
  portEXIT_CRITICAL(&edge_mux);
  return count;
}

DetectResult detectSignal() {
  DetectResult r = {};
  r.valid = false;
  r.type = NONE;

  static EdgeSample e[EDGE_BUFFER_SIZE];
  int n = snapshotEdges(e, EDGE_BUFFER_SIZE);
  if (n < 8) return r; // not enough edges

  // --- Segment stats: a segment is the level held between edge i and i+1. ---
  int segN = n - 1;
  uint64_t sumLvl[2] = {0, 0};
  uint32_t cntLvl[2] = {0, 0};
  uint32_t maxDur = 0;
  for (int i = 0; i < segN; i++) {
    uint32_t d = e[i + 1].t - e[i].t;
    uint8_t lv = e[i].level;
    if (d > maxDur) maxDur = d;
    // ignore the long sync segment when estimating typical pulse/gap widths
    if (d < PPM_SYNC_US) { sumLvl[lv] += d; cntLvl[lv]++; }
  }
  if (cntLvl[0] == 0 && cntLvl[1] == 0) return r;
  uint32_t meanLvl[2];
  meanLvl[0] = cntLvl[0] ? (uint32_t)(sumLvl[0] / cntLvl[0]) : 0xFFFFFFFF;
  meanLvl[1] = cntLvl[1] ? (uint32_t)(sumLvl[1] / cntLvl[1]) : 0xFFFFFFFF;

  // The active "pulse" (separator) level is the short one. Start edges are the
  // edges that transition TO that level (mirrors the ISR's isStartEdge logic).
  uint8_t pulseLvl = (meanLvl[1] <= meanLvl[0]) ? 1 : 0;
  r.positive = (pulseLvl == 1);
  r.pulse_us = clamp16(meanLvl[pulseLvl] == 0xFFFFFFFF ? 0 : meanLvl[pulseLvl]);

  // --- Build start-edge timestamps (edges where new level == pulseLvl). ---
  static uint32_t st[EDGE_BUFFER_SIZE];
  int sN = 0;
  for (int i = 0; i < n; i++) {
    if (e[i].level == pulseLvl) st[sN++] = e[i].t;
  }
  if (sN < 4) return r;

  // Intervals between consecutive start edges (drop non-monotonic guards).
  static uint32_t iv[EDGE_BUFFER_SIZE];
  int ivN = 0;
  int shortCount = 0, longCount = 0;
  for (int j = 0; j < sN - 1; j++) {
    if (st[j + 1] <= st[j]) continue; // torn/garbage guard
    uint32_t d = st[j + 1] - st[j];
    if (d > 200000UL) continue;        // > 200ms: implausible, skip
    iv[ivN++] = d;
    if (d > PPM_SYNC_US) longCount++; else shortCount++;
  }
  if (ivN < 3) return r;

  // --- PWM vs PPM ---
  // PPM has bursts of short intervals separated by sparse long (sync) intervals.
  // PWM has one pulse per period -> essentially no short intervals.
  bool looksPPM = (shortCount >= 2) && (longCount >= 1) &&
                  (shortCount > longCount);

  if (looksPPM) {
    r.type = PPM;
    // Vote channel count across every COMPLETE frame (long .. long boundary):
    // channels = number of short intervals strictly between two consecutive longs.
    // This exactly mirrors the ISR decoder (resets on >2500us, stores otherwise).
    int hist[33] = {0};
    uint64_t framePeriodSum = 0; int framePeriodCnt = 0;
    uint64_t syncSum = 0; int syncCnt = 0;
    int run = 0;            // short intervals since last sync
    bool inFrame = false;   // have we seen a sync to anchor a frame yet
    uint32_t frameStartT = 0;
    for (int k = 0; k < sN - 1; k++) {
      if (st[k + 1] <= st[k]) continue;
      uint32_t d = st[k + 1] - st[k];
      if (d > 200000UL) continue;
      if (d > PPM_SYNC_US) {
        // sync interval lies between st[k] and st[k+1]; st[k+1] begins the frame.
        if (inFrame && run >= 1 && run <= 32) {
          hist[run]++;
          framePeriodSum += (st[k + 1] - frameStartT); // sync-edge to sync-edge
          framePeriodCnt++;
        }
        syncSum += d; syncCnt++;
        inFrame = true;
        frameStartT = st[k + 1]; // anchor of the next frame
        run = 0;
      } else {
        run++;
      }
    }
    // mode of channel counts
    int best = 0, bestCnt = 0;
    for (int c = 1; c <= 32; c++) {
      if (hist[c] > bestCnt) { bestCnt = hist[c]; best = c; }
    }
    if (best > 0 && bestCnt >= 1) {
      r.channels = (uint8_t)best;
      r.frame_ms = framePeriodCnt ? (framePeriodSum / (float)framePeriodCnt) / 1000.0f : 0;
      r.sync_us = syncCnt ? clamp16(syncSum / syncCnt) : 0;
      // require >=2 agreeing frames for a confident result; otherwise still
      // report but it is less certain.
      r.valid = true;
    }
  } else {
    // PWM: one pulse per period; intervals are all ~equal to the period.
    // Use the median of intervals for the period.
    // (Simple selection sort of a copy is fine for <=256 elements, infrequent.)
    static uint32_t tmp[EDGE_BUFFER_SIZE];
    for (int i = 0; i < ivN; i++) tmp[i] = iv[i];
    for (int a = 0; a < ivN; a++) {
      int m = a;
      for (int b = a + 1; b < ivN; b++) if (tmp[b] < tmp[m]) m = b;
      uint32_t t = tmp[a]; tmp[a] = tmp[m]; tmp[m] = t;
    }
    uint32_t period = tmp[ivN / 2];
    r.type = PWM;
    r.freq_hz = period ? 1000000.0f / period : 0;
    // pulse width = mean duration of the active (pulse) level segments
    r.pulse_us = clamp16(meanLvl[pulseLvl] == 0xFFFFFFFF ? 0 : meanLvl[pulseLvl]);
    r.valid = (period > 0);
  }

  return r;
}
