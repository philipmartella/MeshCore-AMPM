#pragma once

#include <cstdint>

// Compute battery percentage from voltage in millivolts.
//
// When OCV_ARRAY is defined by the variant as a comma-separated list of
// exactly 11 uint16 values (open-circuit voltages at 100%, 90%, ..., 10%,
// 0% in 10% steps), a non-linear lookup respects the LiPo discharge curve.
// Otherwise a linear scale between BATT_MIN_MILLIVOLTS (default 3000) and
// BATT_MAX_MILLIVOLTS (default 4200) is used — preserving existing
// behaviour for every variant that hasn't opted into OCV.
//
// Result is always clamped to [0, 100].

#ifdef OCV_ARRAY
namespace mesh {
inline int batteryPercentageFromMillivolts(uint16_t mv) {
  static const uint16_t ocv[] = {OCV_ARRAY};
  static_assert(sizeof(ocv) / sizeof(ocv[0]) == 11,
                "OCV_ARRAY must have exactly 11 values (100%..0% in 10% steps)");
  if (mv >= ocv[0]) return 100;
  if (mv <= ocv[10]) return 0;
  for (int i = 0; i < 10; i++) {
    uint16_t hi = ocv[i];      // higher voltage, higher percent
    uint16_t lo = ocv[i + 1];  // lower voltage, lower percent
    if (mv > lo && mv <= hi) {
      int hiPct = 100 - (i * 10);
      // linear interpolate within the 10% band
      return hiPct - 10 + ((int)(mv - lo) * 10) / (int)(hi - lo);
    }
  }
  return 0;  // unreachable
}
}  // namespace mesh
#else
#ifndef BATT_MIN_MILLIVOLTS
#define BATT_MIN_MILLIVOLTS 3000
#endif
#ifndef BATT_MAX_MILLIVOLTS
#define BATT_MAX_MILLIVOLTS 4200
#endif
namespace mesh {
inline int batteryPercentageFromMillivolts(uint16_t mv) {
  int pct = ((int)mv - BATT_MIN_MILLIVOLTS) * 100
            / (BATT_MAX_MILLIVOLTS - BATT_MIN_MILLIVOLTS);
  if (pct < 0) return 0;
  if (pct > 100) return 100;
  return pct;
}
}  // namespace mesh
#endif
