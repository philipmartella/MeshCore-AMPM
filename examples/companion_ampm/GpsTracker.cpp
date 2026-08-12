#include "GpsTracker.h"

#include <Arduino.h>
#include <SPIFFS.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// File paths under SPIFFS root. Chunk filenames use the format /gps/NNNNNN.chunk
// with a zero-padded 6-digit id so a plain lexical sort matches numeric order.
static constexpr const char* GPS_DIR         = "/gps";
static constexpr const char* GPS_INDEX_PATH  = "/gps/index.dat";
static constexpr size_t      GPS_PATH_MAX    = 32;

static void chunkPath(char* out, size_t out_len, uint32_t id) {
  snprintf(out, out_len, "/gps/%06u.chunk", (unsigned)id);
}

void GpsTracker::begin() {
  // SPIFFS is already begin()-ed in main.cpp setup(); just ensure /gps exists
  // via a probe-and-create. SPIFFS has no real directories, but creating a
  // sentinel keeps ls output tidy and lets us detect a fresh install.
  loadIndex();
}

void GpsTracker::setConfig(uint8_t enabled, uint16_t dist_m, uint16_t heartbeat_s) {
  _enabled     = enabled ? 1 : 0;
  _dist_m      = dist_m;
  _heartbeat_s = heartbeat_s;
}

size_t GpsTracker::usedBytes() const {
  size_t total = 0;
  char path[GPS_PATH_MAX];
  for (uint16_t i = 0; i < _chunk_count; i++) {
    chunkPath(path, sizeof(path), _index[i].chunk_id);
    File f = SPIFFS.open(path, "r");
    if (f) {
      total += f.size();
      f.close();
    }
  }
  return total;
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
  for (uint16_t i = 0; i < _chunk_count; i++) {
    chunkPath(path, sizeof(path), _index[i].chunk_id);
    SPIFFS.remove(path);
  }
  SPIFFS.remove(GPS_INDEX_PATH);
  _chunk_count   = 0;
  _next_chunk_id = 1;
  _total_fixes   = 0;
  _last_fix_set  = false;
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
  if (!f) return;
  if (_chunk_count > 0) {
    f.write((const uint8_t*)_index, sizeof(ChunkIndex) * _chunk_count);
  }
  f.close();
}

void GpsTracker::openNewChunk(uint32_t ts_epoch) {
  if (_chunk_count >= MAX_CHUNKS) {
    // In-memory cap; drop oldest to make room.
    evictOldestIfNeeded();
    if (_chunk_count >= MAX_CHUNKS) return; // still full — nothing to do
  }
  ChunkIndex& e = _index[_chunk_count++];
  e.chunk_id  = _next_chunk_id++;
  e.start_ts  = ts_epoch;
  e.end_ts    = 0;                 // 0 => still writing
  e.fix_count = 0;
  e.reserved  = 0;
  saveIndex();
}

void GpsTracker::writeFix(const Fix& f) {
  // Ensure a current chunk exists and has room.
  bool need_new = (_chunk_count == 0) ||
                  (_index[_chunk_count - 1].fix_count >= FIXES_PER_CHUNK);
  if (need_new) {
    if (_chunk_count > 0) sealCurrentChunk();
    openNewChunk(f.ts_epoch);
    if (_chunk_count == 0) return;  // openNewChunk failed
  }

  ChunkIndex& cur = _index[_chunk_count - 1];
  char path[GPS_PATH_MAX];
  chunkPath(path, sizeof(path), cur.chunk_id);
  File file = SPIFFS.open(path, "a");
  if (!file) return;
  size_t written = file.write((const uint8_t*)&f, sizeof(f));
  file.close();
  if (written != sizeof(f)) return;

  cur.fix_count++;
  cur.end_ts = f.ts_epoch;
  _total_fixes++;

  // Persist the updated index periodically. Once per whole chunk is enough —
  // if we lose power mid-chunk the trailing records are still in the file;
  // start_ts is set on open, end_ts is imprecise but nonzero after seal.
  if ((cur.fix_count % 64) == 0) saveIndex();

  evictOldestIfNeeded();
}

void GpsTracker::sealCurrentChunk() {
  // end_ts is kept up to date on each write; nothing more to do here.
  saveIndex();
}

void GpsTracker::evictOldestIfNeeded() {
  size_t total = SPIFFS.totalBytes();
  size_t used  = SPIFFS.usedBytes();
  if (total == 0) return;
  uint8_t free_pct = (uint8_t)(((total - used) * 100) / total);
  while (free_pct < RING_MIN_FREE_PCT && _chunk_count > 1) {
    // Never drop the currently-writing chunk (last in _index).
    char path[GPS_PATH_MAX];
    chunkPath(path, sizeof(path), _index[0].chunk_id);
    SPIFFS.remove(path);
    _total_fixes -= _index[0].fix_count;
    for (uint16_t i = 1; i < _chunk_count; i++) _index[i - 1] = _index[i];
    _chunk_count--;
    saveIndex();
    used = SPIFFS.usedBytes();
    free_pct = (uint8_t)(((total - used) * 100) / total);
  }
}

// Reference haversine (great-circle). Accurate to sub-metre at the distances
// we care about; the double-precision math cost is trivial at GPS's 1 Hz cadence.
double GpsTracker::haversineMeters(double lat1, double lon1,
                                   double lat2, double lon2) {
  constexpr double R = 6371000.0;
  constexpr double D2R = 0.017453292519943295; // pi/180
  double dlat = (lat2 - lat1) * D2R;
  double dlon = (lon2 - lon1) * D2R;
  double a = sin(dlat / 2) * sin(dlat / 2)
           + cos(lat1 * D2R) * cos(lat2 * D2R)
           * sin(dlon / 2) * sin(dlon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return R * c;
}

void GpsTracker::onFix(uint32_t ts_epoch, double lat, double lon,
                       uint8_t speed_kph, uint16_t course_deg) {
  if (!_enabled) return;
  if (ts_epoch == 0) return;  // RTC not yet synced

  if (_last_fix_set) {
    double moved   = haversineMeters(_last_lat, _last_lon, lat, lon);
    uint32_t dt    = (ts_epoch > _last_fix_ts) ? (ts_epoch - _last_fix_ts) : 0;
    if (moved < (double)_dist_m && dt < (uint32_t)_heartbeat_s) return;
  }

  Fix f;
  f.ts_epoch    = ts_epoch;
  f.lat_e6      = (int32_t)lround(lat * 1e6);
  f.lon_e6      = (int32_t)lround(lon * 1e6);
  f.speed_kph   = speed_kph;
  f.course_deg  = course_deg;
  f.reserved    = 0;
  writeFix(f);

  _last_fix_set = true;
  _last_fix_ts  = ts_epoch;
  _last_lat     = lat;
  _last_lon     = lon;
}
