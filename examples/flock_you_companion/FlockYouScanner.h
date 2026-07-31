#pragma once

#include <cstddef>
#include <cstdint>

/*
 * Wi-Fi promiscuous-mode packet sniffer engine.
 *
 * Owns the ESP32-S3 Wi-Fi driver in WIFI_MODE_NULL + promiscuous mode for
 * the duration of a scanning session. Meshcore's LoRa mesh and BLE both run
 * on other radios/peripherals and are unaffected; only the 2.4 GHz Wi-Fi
 * radio is claimed. When start() is called the driver initialises coex
 * biased toward BT so an existing BLE companion connection stays alive.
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

bool start(DetectionSink sink);
void stop();
void tick(uint32_t now_ms);
bool isRunning();
size_t detectionCount();
uint8_t currentChannel();

} // namespace FlockYouScanner
