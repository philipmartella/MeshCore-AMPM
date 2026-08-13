#pragma once

#include <cstdint>
#include <cstddef>

class LocationProvider;

// GPS track logger — two-state adaptive cadence stored on SPIFFS under /gps/.
//
// STATIONARY (default at boot): sample every stat_hb_s seconds.
// MOVING: sample every move_hb_s seconds.
//
// In either mode, a fix is written only if the position has moved dist_m from
// the last logged position — GPS jitter under that threshold is filtered.
// State transitions are driven by the GPS-reported speed:
//   STATIONARY -> MOVING when speed >= move_speed_kph on any tick.
//   MOVING     -> STATIONARY when speed < move_speed_kph continuously for
//                 stat_hb_s seconds (checked only at move_hb_s ticks).
//
// Fixes with implausible timestamps (RTC not yet synced, or non-monotonic)
// are dropped. This prevents the pre-sync noise that dominated pre-refactor
// tracks and stops chunks from mixing wall-clock jumps.
//
// Fixes are appended to a current 32 KB chunk; when full, the chunk is sealed
// and a new one opened. When storage headroom drops below RING_MIN_FREE_PCT
// the oldest sealed chunk is deleted. All state is persisted; safe to reboot.
//
// Config lives in NodePrefs (gps_log_enabled / gps_log_dist_m /
// gps_log_stat_hb_s / gps_log_move_hb_s / gps_log_move_speed_kph). Set via
// the companion protocol's SET_SETTING frames; call setConfig() whenever
// prefs change so the tracker picks up new values.

class GpsTracker {
public:
  enum class State : uint8_t { STATIONARY = 0, MOVING = 1 };

  // 16 B packed on-disk record. Keep in sync with the file format if edited.
  struct __attribute__((packed)) Fix {
    uint32_t ts_epoch;      // Unix seconds
    int32_t  lat_e6;        // degrees * 1e6
    int32_t  lon_e6;        // degrees * 1e6
    uint8_t  speed_kph;     // 0-255
    uint16_t course_deg;    // 0-359, whole degrees
    uint8_t  reserved;      // future flags
  };
  static_assert(sizeof(Fix) == 16, "Fix must remain 16 bytes on disk");

  // 16 B packed index entry; /gps/index.dat is a flat array of these.
  struct __attribute__((packed)) ChunkIndex {
    uint32_t chunk_id;      // matches /gps/NNNNNN.chunk filename
    uint32_t start_ts;      // ts_epoch of first fix in chunk
    uint32_t end_ts;        // ts_epoch of last fix in chunk (0 while current)
    uint16_t fix_count;     // records in chunk so far
    uint16_t reserved;
  };
  static_assert(sizeof(ChunkIndex) == 16, "ChunkIndex must remain 16 bytes");

  void begin();
  void setConfig(uint8_t enabled,
                 uint16_t dist_m,
                 uint16_t stat_hb_s,
                 uint16_t move_hb_s,
                 uint8_t  move_speed_kph);

  // Called from the main loop (typically at 1 Hz). The tracker internally
  // throttles to the current mode's heartbeat, so calling more often is
  // cheap. `now_ms` = millis(), `ts_epoch` = RTC epoch (may be 0 pre-sync),
  // `loc` = the shared LocationProvider (may be null / no fix — handled).
  void tick(uint32_t now_ms, uint32_t ts_epoch, LocationProvider* loc);

  // Read-only accessors for status / diagnostics.
  uint32_t totalFixes() const { return _total_fixes; }
  uint16_t chunkCount() const { return _chunk_count; }
  size_t   usedBytes()  const;
  State    state()      const { return _state; }

  uint16_t copyIndex(uint16_t start_idx, uint16_t max_count, ChunkIndex* out) const;
  uint32_t readChunkBytes(uint32_t chunk_id, uint32_t offset,
                          uint8_t* out, uint32_t max_bytes) const;
  void clearAll();

private:
  static constexpr uint32_t CHUNK_BYTES        = 32 * 1024;
  static constexpr uint32_t FIXES_PER_CHUNK    = CHUNK_BYTES / sizeof(Fix); // 2048
  static constexpr uint8_t  RING_MIN_FREE_PCT  = 15;   // trim when free% < this
  // Hard cap on in-memory index. min_spiffs.csv (~380 KB SPIFFS) tops out
  // around 11 chunks; no_ota.csv (~2 MB) around 60. 32 is comfortably above
  // either realistic ceiling and saves ~3.5 KB vs the initial 256.
  static constexpr uint16_t MAX_CHUNKS         = 32;
  // Refuse fixes whose RTC epoch predates this — RTC clearly not yet synced.
  // 2025-01-01T00:00:00Z. Any real MeshCore GPS deployment will be after.
  static constexpr uint32_t RTC_MIN_EPOCH      = 1735689600UL;

  // Config (mirrored from NodePrefs via setConfig).
  uint8_t  _enabled        = 0;
  uint16_t _dist_m         = 25;
  uint16_t _stat_hb_s      = 300;
  uint16_t _move_hb_s      = 15;
  uint8_t  _move_speed_kph = 5;

  // Runtime state.
  State    _state          = State::STATIONARY;
  uint32_t _next_sample_ms = 0;      // millis() gate for the next tick
  uint32_t _slow_since_ms  = 0;      // 0 = not slow; else millis when slow began
  bool     _last_logged_set = false;
  uint32_t _last_logged_ts = 0;
  double   _last_lat       = 0;
  double   _last_lon       = 0;

  ChunkIndex _index[MAX_CHUNKS];
  uint16_t   _chunk_count = 0;
  uint32_t   _next_chunk_id = 1;
  uint32_t   _total_fixes = 0;

  void loadIndex();
  void saveIndex();
  void openNewChunk(uint32_t ts_epoch);
  void writeFix(const Fix& f);
  void sealCurrentChunk();
  void evictOldestIfNeeded();
  static double haversineMeters(double lat1, double lon1, double lat2, double lon2);
};
