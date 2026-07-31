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
 * PreferBT when BLE is up (protects the phone-companion connection),
 * PreferWifi when BLE is off (maximises probe capture).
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
};

using DetectionSink = void (*)(const Detection &);

enum class CoexBias {
    PreferBT,     // protect BLE link (adv or connected)
    PreferWifi,   // maximise scanner throughput when BLE is off
};

// If already running, start() internally stops first (clean re-arm with the
// new sink and dedupe/detection state cleared) before re-initialising.
bool start(DetectionSink sink, CoexBias initial_bias);
void stop();
void tick(uint32_t now_ms);
bool isRunning();
size_t detectionCount();
uint8_t currentChannel();

// Runtime coex adjustment. No-op if scanner isn't active.
void setCoexBias(CoexBias bias);

} // namespace FlockYouScanner
