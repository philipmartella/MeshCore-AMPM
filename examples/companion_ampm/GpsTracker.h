#pragma once

#include <stdint.h>
#include <stddef.h>

// GPS track logger — always-on ring stored on SPIFFS under /gps/.
// Fixes are appended to a current 32 KB chunk; when full, the chunk is sealed
// and a new one opened. When storage headroom drops below RING_MIN_FREE_PCT
// the oldest sealed chunk is deleted. All state is persisted; safe to reboot.
//
// Trigger: on each valid GPS fix passed via onFix(), a new record is written
// only if EITHER the moved distance since last logged fix is >= dist_m
// OR the elapsed wall-clock time is >= heartbeat_s. This throws away noise
// while parked (distance filter) yet keeps a slow-drift heartbeat.
//
// Config lives in NodePrefs (gps_log_enabled / gps_log_dist_m /
// gps_log_heartbeat_s). Set via the companion protocol's SET_SETTING frames;
// call setConfig() whenever prefs change so the tracker picks up new values.

class GpsTracker {
public:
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
  void setConfig(uint8_t enabled, uint16_t dist_m, uint16_t heartbeat_s);

  // Feed a valid GPS fix. Called from the main loop when the location
  // provider reports isValid(). Rate-limited internally by the trigger.
  void onFix(uint32_t ts_epoch, double lat, double lon,
             uint8_t speed_kph, uint16_t course_deg);

  // Read-only accessors for status / diagnostics.
  uint32_t totalFixes() const { return _total_fixes; }
  uint16_t chunkCount() const { return _chunk_count; }
  size_t   usedBytes() const;

  // Snapshot up to max_count index entries starting at start_idx; returns count copied.
  uint16_t copyIndex(uint16_t start_idx, uint16_t max_count, ChunkIndex* out) const;

  // Read up to max_bytes from the chunk with matching id, starting at byte offset.
  // Returns bytes read (0 on missing chunk or read past end). Safe against
  // concurrent writer since the current chunk is opened in append mode elsewhere.
  uint32_t readChunkBytes(uint32_t chunk_id, uint32_t offset,
                          uint8_t* out, uint32_t max_bytes) const;

  // Wipe all chunks + index and reset in-memory state. Preserves configuration.
  void clearAll();

private:
  static constexpr uint32_t CHUNK_BYTES        = 32 * 1024;
  static constexpr uint32_t FIXES_PER_CHUNK    = CHUNK_BYTES / sizeof(Fix); // 2048
  static constexpr uint8_t  RING_MIN_FREE_PCT  = 15;  // trim when free% < this
  static constexpr uint16_t MAX_CHUNKS         = 256; // hard cap on in-memory index

  uint8_t  _enabled       = 0;
  uint16_t _dist_m        = 10;
  uint16_t _heartbeat_s   = 1800;

  bool     _last_fix_set  = false;
  uint32_t _last_fix_ts   = 0;
  double   _last_lat      = 0;
  double   _last_lon      = 0;

  ChunkIndex _index[MAX_CHUNKS];
  uint16_t   _chunk_count = 0;   // number of entries in _index[]
  uint32_t   _next_chunk_id = 1; // monotonic
  uint32_t   _total_fixes = 0;

  void loadIndex();
  void saveIndex();
  void openNewChunk(uint32_t ts_epoch);
  void writeFix(const Fix& f);
  void sealCurrentChunk();
  void evictOldestIfNeeded();
  static double haversineMeters(double lat1, double lon1, double lat2, double lon2);
};
