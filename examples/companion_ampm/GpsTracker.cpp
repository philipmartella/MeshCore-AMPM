#include "GpsTracker.h"

#include <Arduino.h>
#include <MeshCore.h>
#include <SPIFFS.h>
#include <climits>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <helpers/sensors/LocationProvider.h>

// File paths under SPIFFS root. Chunk filenames use the format /gps/NNNNNN.chunk
// with a zero-padded 6-digit id so a plain lexical sort matches numeric order.
static constexpr const char* GPS_DIR         = "/gps";
static constexpr const char* GPS_INDEX_PATH  = "/gps/index.dat";
static constexpr size_t      GPS_PATH_MAX    = 32;

static void chunkPath(char* out, size_t out_len, uint32_t id) {
  snprintf(out, out_len, "/gps/%06u.chunk", (unsigned)id);
}

void GpsTracker::begin() {
  // SPIFFS is already begin()-ed in main.cpp setup(); just load our index.
  loadIndex();
  MESH_DEBUG_PRINTLN("GpsTracker: loaded %u chunks, %u fixes",
                     (unsigned)_chunk_count, (unsigned)_total_fixes);
}

void GpsTracker::setConfig(uint8_t enabled,
                           uint16_t dist_m,
                           uint16_t stat_hb_s,
                           uint16_t move_hb_s,
                           uint8_t  move_speed_kph) {
  _enabled        = enabled ? 1 : 0;
  _dist_m         = dist_m;
  _stat_hb_s      = stat_hb_s;
  _move_hb_s      = move_hb_s;
  _move_speed_kph = move_speed_kph;
}

size_t GpsTracker::usedBytes() const {
  // Sum from the in-memory index — every chunk is fix_count records of
  // known size, so no SPIFFS I/O is needed. Cheap even with many chunks.
  size_t total = 0;
  for (uint16_t i = 0; i < _chunk_count; i++) {
    total += (size_t)_index[i].fix_count * sizeof(Fix);
  }
  return total;
}

void GpsTracker::loadIndex() {
  _chunk_count = 0;
  _next_chunk_id = 1;
  _total_fixes = 0;

  File f = SPIFFS.open(GPS_INDEX_PATH, "r");
  if (!f) return;

  while (_chunk_count < MAX_CHUNKS) {
    ChunkIndex e;
    size_t n = f.read((uint8_t*)&e, sizeof(e));
    if (n != sizeof(e)) break;
    _index[_chunk_count++] = e;
    _total_fixes += e.fix_count;
    if (e.chunk_id >= _next_chunk_id) _next_chunk_id = e.chunk_id + 1;
  }
  f.close();
}

void GpsTracker::saveIndex() {
  File f = SPIFFS.open(GPS_INDEX_PATH, "w");
  if (!f) {
    MESH_DEBUG_PRINTLN("GpsTracker::saveIndex open FAIL");
    return;
  }
  if (_chunk_count > 0) {
    f.write((const uint8_t*)_index, sizeof(ChunkIndex) * _chunk_count);
  }
  f.close();
}

void GpsTracker::openNewChunk(uint32_t ts_epoch) {
  if (_chunk_count >= MAX_CHUNKS) {
    evictOldestIfNeeded();
    if (_chunk_count >= MAX_CHUNKS) {
      MESH_DEBUG_PRINTLN("GpsTracker: chunk table full after eviction — dropping fix");
      return;
    }
  }
  ChunkIndex& e = _index[_chunk_count++];
  e.chunk_id  = _next_chunk_id++;
  e.start_ts  = ts_epoch;
  e.end_ts    = 0;                 // 0 => still writing
  e.fix_count = 0;
  e.reserved  = 0;
  saveIndex();
  MESH_DEBUG_PRINTLN("GpsTracker: opened chunk %u", (unsigned)e.chunk_id);
}

void GpsTracker::writeFix(const Fix& f) {
  bool need_new = (_chunk_count == 0) ||
                  (_index[_chunk_count - 1].fix_count >= FIXES_PER_CHUNK);
  if (need_new) {
    if (_chunk_count > 0) sealCurrentChunk();
    // Check ring-eviction only at chunk boundaries — a single fix can't
    // meaningfully change SPIFFS usage, but a new 32 KB chunk can. This
    // avoids the SPIFFS.totalBytes/usedBytes scan on every fix write.
    evictOldestIfNeeded();
    openNewChunk(f.ts_epoch);
    if (_chunk_count == 0) return;
  }

  ChunkIndex& cur = _index[_chunk_count - 1];
  char path[GPS_PATH_MAX];
  chunkPath(path, sizeof(path), cur.chunk_id);
  File file = SPIFFS.open(path, "a");
  if (!file) {
    MESH_DEBUG_PRINTLN("GpsTracker: append open %s FAIL", path);
    return;
  }
  size_t written = file.write((const uint8_t*)&f, sizeof(f));
  file.close();
  if (written != sizeof(f)) {
    MESH_DEBUG_PRINTLN("GpsTracker: torn write on %s (%u/%u)",
                       path, (unsigned)written, (unsigned)sizeof(f));
    return;
  }

  cur.fix_count++;
  cur.end_ts = f.ts_epoch;
  _total_fixes++;

  if ((cur.fix_count % 64) == 0) saveIndex();
}

void GpsTracker::sealCurrentChunk() {
  saveIndex();
}

void GpsTracker::evictOldestIfNeeded() {
  size_t total = SPIFFS.totalBytes();
  size_t used  = SPIFFS.usedBytes();
  if (total == 0) return;
  uint8_t free_pct = (uint8_t)(((total - used) * 100) / total);
  while (free_pct < RING_MIN_FREE_PCT && _chunk_count > 1) {
    char path[GPS_PATH_MAX];
    chunkPath(path, sizeof(path), _index[0].chunk_id);
    uint16_t evicted_fixes = _index[0].fix_count;
    SPIFFS.remove(path);
    _total_fixes -= evicted_fixes;
    for (uint16_t i = 1; i < _chunk_count; i++) _index[i - 1] = _index[i];
    _chunk_count--;
    saveIndex();
    used = SPIFFS.usedBytes();
    free_pct = (uint8_t)(((total - used) * 100) / total);
    MESH_DEBUG_PRINTLN("GpsTracker: evicted %s (%u fixes) — SPIFFS free %u%%",
                       path, (unsigned)evicted_fixes, (unsigned)free_pct);
  }
}

double GpsTracker::haversineMeters(double lat1, double lon1,
                                   double lat2, double lon2) {
  constexpr double R = 6371000.0;
  constexpr double D2R = 0.017453292519943295;
  double dlat = (lat2 - lat1) * D2R;
  double dlon = (lon2 - lon1) * D2R;
  double a = sin(dlat / 2) * sin(dlat / 2)
           + cos(lat1 * D2R) * cos(lat2 * D2R)
           * sin(dlon / 2) * sin(dlon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return R * c;
}

void GpsTracker::tick(uint32_t now_ms, uint32_t ts_epoch, LocationProvider* loc) {
  if (!_enabled) return;

  // Throttle to the current mode's heartbeat. Signed cast handles millis()
  // wraparound the same way we've done elsewhere in the codebase.
  if ((int32_t)(now_ms - _next_sample_ms) < 0) return;
  uint32_t hb_s = (_state == State::MOVING) ? _move_hb_s : _stat_hb_s;
  _next_sample_ms = now_ms + (uint32_t)hb_s * 1000UL;

  // GPS + RTC sanity gates. Anything unresolved here drops the tick silently.
  if (!loc || !loc->isValid()) return;
  if (ts_epoch < RTC_MIN_EPOCH) return;
  if (_last_logged_set && ts_epoch <= _last_logged_ts) return;

  // Pull position + speed + course now — all cheap, non-blocking.
  double lat = (double)loc->getLatitude()  / 1e6;
  double lon = (double)loc->getLongitude() / 1e6;
  long raw_crs = loc->getCourse();
  long raw_spd = loc->getSpeed();
  uint16_t course_deg = (raw_crs == LONG_MIN) ? 0
                          : (uint16_t)((raw_crs / 1000) % 360);
  // getSpeed() returns knots × 1000. knots → kph = ×1.852.
  uint32_t kph = (raw_spd == LONG_MIN) ? 0
                   : (uint32_t)((raw_spd * 1852L + 500000L) / 1000000L);
  uint8_t kph8 = (kph > 255) ? 255 : (uint8_t)kph;

  // Distance filter applies in BOTH modes. First-ever fix always logs to
  // establish the baseline.
  bool should_log = true;
  if (_last_logged_set) {
    double moved = haversineMeters(_last_lat, _last_lon, lat, lon);
    should_log = (moved >= (double)_dist_m);
  }

  if (should_log) {
    Fix f;
    f.ts_epoch   = ts_epoch;
    f.lat_e6     = (int32_t)lround(lat * 1e6);
    f.lon_e6     = (int32_t)lround(lon * 1e6);
    f.speed_kph  = kph8;
    f.course_deg = course_deg;
    f.reserved   = 0;
    writeFix(f);
    _last_logged_set = true;
    _last_logged_ts  = ts_epoch;
    _last_lat        = lat;
    _last_lon        = lon;
  }

  // ── State transitions ─────────────────────────────────────────
  if (_state == State::STATIONARY) {
    if (kph >= _move_speed_kph) {
      _state = State::MOVING;
      _slow_since_ms = 0;
      // Next tick fires at MOVING cadence.
      _next_sample_ms = now_ms + (uint32_t)_move_hb_s * 1000UL;
      MESH_DEBUG_PRINTLN("GpsTracker: STATIONARY -> MOVING (speed=%u kph)",
                         (unsigned)kph);
    }
  } else {  // MOVING
    if (kph < _move_speed_kph) {
      if (_slow_since_ms == 0) _slow_since_ms = now_ms;
      if ((now_ms - _slow_since_ms) >= (uint32_t)_stat_hb_s * 1000UL) {
        _state = State::STATIONARY;
        _slow_since_ms = 0;
        _next_sample_ms = now_ms + (uint32_t)_stat_hb_s * 1000UL;
        MESH_DEBUG_PRINTLN("GpsTracker: MOVING -> STATIONARY (slow >=%us)",
                           (unsigned)_stat_hb_s);
      }
    } else {
      _slow_since_ms = 0;
    }
  }
}

uint16_t GpsTracker::copyIndex(uint16_t start_idx, uint16_t max_count,
                               ChunkIndex* out) const {
  if (!out || start_idx >= _chunk_count) return 0;
  uint16_t avail = _chunk_count - start_idx;
  uint16_t n = (max_count < avail) ? max_count : avail;
  memcpy(out, &_index[start_idx], n * sizeof(ChunkIndex));
  return n;
}

uint32_t GpsTracker::readChunkBytes(uint32_t chunk_id, uint32_t offset,
                                    uint8_t* out, uint32_t max_bytes) const {
  if (!out || max_bytes == 0) return 0;
  char path[GPS_PATH_MAX];
  chunkPath(path, sizeof(path), chunk_id);
  File f = SPIFFS.open(path, "r");
  if (!f) return 0;
  size_t sz = f.size();
  if (offset >= sz) { f.close(); return 0; }
  size_t remaining = sz - offset;
  uint32_t to_read = (max_bytes < remaining) ? max_bytes : (uint32_t)remaining;
  f.seek(offset, SeekSet);
  int got = f.read(out, to_read);
  f.close();
  return (got > 0) ? (uint32_t)got : 0;
}

void GpsTracker::clearAll() {
  char path[GPS_PATH_MAX];
  uint16_t wiped_chunks = _chunk_count;
  uint32_t wiped_fixes  = _total_fixes;
  for (uint16_t i = 0; i < _chunk_count; i++) {
    chunkPath(path, sizeof(path), _index[i].chunk_id);
    SPIFFS.remove(path);
  }
  SPIFFS.remove(GPS_INDEX_PATH);
  _chunk_count     = 0;
  _next_chunk_id   = 1;
  _total_fixes     = 0;
  _last_logged_set = false;
  MESH_DEBUG_PRINTLN("GpsTracker: cleared %u chunks (%u fixes)",
                     (unsigned)wiped_chunks, (unsigned)wiped_fixes);
}
