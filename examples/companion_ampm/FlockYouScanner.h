#pragma once

#include <cstddef>
#include <cstdint>

/*
 * Wi-Fi promiscuous-mode packet sniffer engine.
 *
 * Owns the ESP32-S3 Wi-Fi driver in WIFI_MODE_NULL + promiscuous mode for
 * the duration of a scanning session. Meshcore's LoRa mesh and BLE both run
 * on other radios/peripherals and are unaffected; only the 2.4 GHz Wi-Fi
 * radio is claimed. Coex arbitration is caller-driven via CoexBias — pass
 * PREFER_BT when BLE is up (protects the phone-companion connection),
 * PREFER_WIFI when BLE is off (maximises probe capture).
 *
 * ISR-side hot path lives in IRAM; alerts land in a lock-free ring drained
 * from tick() at loop rate.
 */
namespace FlockYouScanner
{

struct Detection {
    char mac[18];
    int8_t rssi;
    uint8_t channel;
    uint16_t count;
    bool isNewMac;
    // GPS snapshot taken at drain time (loop context). hasGps=false when the
    // provider is unset or reports no fix.
    bool hasGps;
    int32_t lat_e6;
    int32_t lon_e6;
};

using DetectionSink = void (*)(const Detection &);

// Optional GPS provider — populates out params with current fix in
// microdegrees (NMEA native format). Returns true if a valid fix exists.
// Registered once at boot via setGpsProvider(); called from drain-loop
// context, not ISR, so I2C/UART access is fine.
using GpsSnapshotFn = bool (*)(int32_t &lat_e6, int32_t &lon_e6);
void setGpsProvider(GpsSnapshotFn fn);

enum class CoexBias {
    PREFER_BT,     // protect BLE link (adv or connected)
    PREFER_WIFI,   // maximise scanner throughput when BLE is off
};

// If already running, start() internally stops first (clean re-arm with
// alert queue and dedupe state cleared) before re-initialising. The
// detection table is preserved across start/stop cycles — clear it via
// clearHistory() if you want a fresh count.
bool start(DetectionSink sink, CoexBias initial_bias);
void stop();
void tick(uint32_t now_ms);
bool isRunning();
size_t detectionCount();
uint8_t currentChannel();

// Number of MACs currently in the 5s per-MAC alert-cooldown table (0..8).
// Snapshot at call time. Pass current millis().
size_t dedupeActiveCount(uint32_t now_ms);

// Runtime coex adjustment. No-op if scanner isn't active.
void setCoexBias(CoexBias bias);

// Session persistence — SPIFFS-backed, matches upstream's session.json role
// but in a compact packed-binary format. loadPersisted() populates the
// detection table from disk (call once at boot after SPIFFS.begin()).
// saveIfDirty() writes to disk when the table has changed AND at least
// AUTOSAVE_INTERVAL_MS has elapsed since the last save.
bool loadPersisted();
void saveIfDirty(uint32_t now_ms);
void clearHistory();  // wipes detTable + persisted file

// Public export view of a detection — matches the on-disk FYDetection layout
// exactly so meshcli can round-trip these bytes without re-parsing. Keep this
// struct in lockstep with the internal one; version-bump SESSION_FILE_VERSION
// if the layout ever changes.
struct __attribute__((packed)) DetectionRecord {
    uint8_t  mac[6];       // raw MAC bytes
    int8_t   rssi;
    uint8_t  channel;
    uint32_t lastSeen;     // scanner millis stamp (0 = loaded from disk, unseen this session)
    uint16_t count;
    uint8_t  hasGps;       // 0/1
    int32_t  lat_e6;
    int32_t  lon_e6;
};

// Snapshot up to max_count records starting at start_idx; returns count copied.
// Safe to call from loop context; detTable is only mutated in loop context.
size_t copyDetections(size_t start_idx, size_t max_count, DetectionRecord* out);

CoexBias getCoexBias();

} // namespace FlockYouScanner
