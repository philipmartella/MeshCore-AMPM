#include <Arduino.h>   // needed for PlatformIO
#include <Mesh.h>
#include "MyMesh.h"
#if defined(ESP32) && (ENV_INCLUDE_GPS == 1)
  #include "GpsTracker.h"
  #include <helpers/sensors/LocationProvider.h>
  // Non-static so MyMesh.cpp can extern it for the CMD_GPS_TRACK_* handlers.
  GpsTracker gps_tracker;
#endif
#ifdef ESP32
#include "FlockYouScanner.h"

// GPS shim handed to FlockYouScanner so new-MAC detections can be tagged
// with the current fix. Reads Meshcore's cached position (updated by the
// sensor loop only when the provider reports isValid — so a nonzero value
// implies we had a valid fix at some point this power-cycle). 0,0 is the
// "no fix yet" sentinel matching Meshcore's own default.
static bool flockyouGpsSnapshot(int32_t &lat_e6, int32_t &lon_e6) {
  if (sensors.node_lat == 0.0 && sensors.node_lon == 0.0) return false;
  lat_e6 = (int32_t)(sensors.node_lat * 1000000.0);
  lon_e6 = (int32_t)(sensors.node_lon * 1000000.0);
  return true;
}
#endif

// Believe it or not, this std C function is busted on some platforms!
static uint32_t _atoi(const char* sp) {
  uint32_t n = 0;
  while (*sp && *sp >= '0' && *sp <= '9') {
    n *= 10;
    n += (*sp++ - '0');
  }
  return n;
}

#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  #include <InternalFileSystem.h>
  #if defined(QSPIFLASH)
    #include <CustomLFS_QSPIFlash.h>
    DataStore store(InternalFS, QSPIFlash, rtc_clock);
  #else
  #if defined(EXTRAFS)
    #include <CustomLFS.h>
    CustomLFS ExtraFS(0xD4000, 0x19000, 128);
    DataStore store(InternalFS, ExtraFS, rtc_clock);
  #else
    DataStore store(InternalFS, rtc_clock);
  #endif
  #endif
#elif defined(RP2040_PLATFORM)
  #include <LittleFS.h>
  DataStore store(LittleFS, rtc_clock);
#elif defined(ESP32)
  #include <SPIFFS.h>
  DataStore store(SPIFFS, rtc_clock);
#endif

#ifdef ESP32
  #ifdef WIFI_SSID
    #include <helpers/esp32/SerialWifiInterface.h>
    SerialWifiInterface serial_interface;
    #ifndef TCP_PORT
      #define TCP_PORT 5000
    #endif
  #elif defined(DUAL_TRANSPORT)
    // BT-toggle-driven router: BT on -> BLE; BT off -> USB.
    // Requires BLE_PIN_CODE to also be defined for the BLE child.
    #include <helpers/esp32/SerialBLEInterface.h>
    #include <helpers/ArduinoSerialInterface.h>
    #include "RoutedSerialInterface.h"
    SerialBLEInterface       ble_iface;
    ArduinoSerialInterface   usb_iface;
    RoutedSerialInterface    serial_interface(&ble_iface, &usb_iface);
  #elif defined(BLE_PIN_CODE)
    #include <helpers/esp32/SerialBLEInterface.h>
    SerialBLEInterface serial_interface;
  #elif defined(SERIAL_RX)
    #include <helpers/ArduinoSerialInterface.h>
    ArduinoSerialInterface serial_interface;
    HardwareSerial companion_serial(1);
  #else
    #include <helpers/ArduinoSerialInterface.h>
    ArduinoSerialInterface serial_interface;
  #endif
#elif defined(RP2040_PLATFORM)
  //#ifdef WIFI_SSID
  //  #include <helpers/rp2040/SerialWifiInterface.h>
  //  SerialWifiInterface serial_interface;
  //  #ifndef TCP_PORT
  //    #define TCP_PORT 5000
  //  #endif
  // #elif defined(BLE_PIN_CODE)
  //   #include <helpers/rp2040/SerialBLEInterface.h>
  //   SerialBLEInterface serial_interface;
  #if defined(SERIAL_RX)
    #include <helpers/ArduinoSerialInterface.h>
    ArduinoSerialInterface serial_interface;
    HardwareSerial companion_serial(1);
  #else
    #include <helpers/ArduinoSerialInterface.h>
    ArduinoSerialInterface serial_interface;
  #endif
#elif defined(NRF52_PLATFORM)
  #ifdef BLE_PIN_CODE
    #include <helpers/nrf52/SerialBLEInterface.h>
    SerialBLEInterface serial_interface;
  #else
    #include <helpers/ArduinoSerialInterface.h>
    ArduinoSerialInterface serial_interface;
  #endif
#elif defined(STM32_PLATFORM)
  #include <helpers/ArduinoSerialInterface.h>
  ArduinoSerialInterface serial_interface;
#else
  #error "need to define a serial interface"
#endif

/* GLOBAL OBJECTS */
#ifdef DISPLAY_CLASS
  #include "UITask.h"
  UITask ui_task(&board, &serial_interface);
#endif

StdRNG fast_rng;
SimpleMeshTables tables;
MyMesh the_mesh(radio_driver, fast_rng, rtc_clock, tables, store
   #ifdef DISPLAY_CLASS
      , &ui_task
   #endif
);

/* END GLOBAL OBJECTS */

void halt() {
  while (1) ;
}

/* WIFI RECONNECT TRACKERS */
#if defined(ESP32) && defined(WIFI_SSID)
  bool wifi_needs_reconnect = false;
  unsigned long last_wifi_reconnect_attempt = 0;
#endif

void setup() {
  Serial.begin(115200);

  board.begin();

#ifdef DISPLAY_CLASS
  DisplayDriver* disp = NULL;
  if (display.begin()) {
    disp = &display;
    disp->startFrame();
  #ifdef ST7789
    disp->setTextSize(2);
  #endif
    disp->drawTextCentered(disp->width() / 2, 28, "Loading...");
    disp->endFrame();
  }
#endif

  if (!radio_init()) { halt(); }

  fast_rng.begin(radio_driver.getRngSeed());

#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  InternalFS.begin();
  #if defined(QSPIFLASH)
    if (!QSPIFlash.begin()) {
      // debug output might not be available at this point, might be too early. maybe should fall back to InternalFS here?
      MESH_DEBUG_PRINTLN("CustomLFS_QSPIFlash: failed to initialize");
    } else {
      MESH_DEBUG_PRINTLN("CustomLFS_QSPIFlash: initialized successfully");
    }
  #else
  #if defined(EXTRAFS)
      ExtraFS.begin();
  #endif
  #endif
  store.begin();
  the_mesh.begin(
    #ifdef DISPLAY_CLASS
        disp != NULL
    #else
        false
    #endif
  );

#ifdef BLE_PIN_CODE
  serial_interface.begin(BLE_NAME_PREFIX, the_mesh.getNodePrefs()->node_name, the_mesh.getBLEPin());
#else
  serial_interface.begin(Serial);
#endif
  the_mesh.startInterface(serial_interface);
#elif defined(RP2040_PLATFORM)
  LittleFS.begin();
  store.begin();
  the_mesh.begin(
    #ifdef DISPLAY_CLASS
        disp != NULL
    #else
        false
    #endif
  );

  //#ifdef WIFI_SSID
  //  WiFi.begin(WIFI_SSID, WIFI_PWD);
  //  serial_interface.begin(TCP_PORT);
  // #elif defined(BLE_PIN_CODE)
  //   char dev_name[32+16];
  //   sprintf(dev_name, "%s%s", BLE_NAME_PREFIX, the_mesh.getNodeName());
  //   serial_interface.begin(dev_name, the_mesh.getBLEPin());
  #if defined(SERIAL_RX)
    companion_serial.setPins(SERIAL_RX, SERIAL_TX);
    companion_serial.begin(115200);
    serial_interface.begin(companion_serial);
  #else
    serial_interface.begin(Serial);
  #endif
    the_mesh.startInterface(serial_interface);
#elif defined(ESP32)
  SPIFFS.begin(true);
  store.begin();
  the_mesh.begin(
    #ifdef DISPLAY_CLASS
        disp != NULL
    #else
        false
    #endif
  );

#ifdef WIFI_SSID
  board.setInhibitSleep(true);   // prevent sleep when WiFi is active
  WiFi.setAutoReconnect(true);

  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info){
      if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
          WIFI_DEBUG_PRINTLN("WiFi disconnected. Flagging for reconnect...");
          wifi_needs_reconnect = true;
      } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
          WIFI_DEBUG_PRINTLN("WiFi connected successfully!");
          wifi_needs_reconnect = false;
      }
  });

  WiFi.begin(WIFI_SSID, WIFI_PWD);
  serial_interface.begin(TCP_PORT);
#elif defined(DUAL_TRANSPORT)
  // Bring up both transports; the router's enable()/disable() (driven by
  // the BT toggle in the UI) picks which one is actually listening.
  ble_iface.begin(BLE_NAME_PREFIX, the_mesh.getNodePrefs()->node_name, the_mesh.getBLEPin());
  usb_iface.begin(Serial);
#elif defined(BLE_PIN_CODE)
  serial_interface.begin(BLE_NAME_PREFIX, the_mesh.getNodePrefs()->node_name, the_mesh.getBLEPin());
#elif defined(SERIAL_RX)
  companion_serial.setPins(SERIAL_RX, SERIAL_TX);
  companion_serial.begin(115200);
  serial_interface.begin(companion_serial);
#else
  serial_interface.begin(Serial);
#endif
  the_mesh.startInterface(serial_interface);
#else
  #error "need to define filesystem"
#endif

  sensors.begin();

#ifdef ESP32
  FlockYouScanner::setGpsProvider(&flockyouGpsSnapshot);
  FlockYouScanner::loadPersisted();   // populate detection table from disk
#endif

#if ENV_INCLUDE_GPS == 1
  the_mesh.applyGpsPrefs();
#endif

#if defined(ESP32) && (ENV_INCLUDE_GPS == 1)
  gps_tracker.begin();
  {
    const NodePrefs* p = the_mesh.getNodePrefs();
    gps_tracker.setConfig(p->gps_log_enabled, p->gps_log_dist_m, p->gps_log_heartbeat_s);
  }
#endif

#ifdef DISPLAY_CLASS
  ui_task.begin(disp, &sensors, the_mesh.getNodePrefs());  // still want to pass this in as dependency, as prefs might be moved
#endif

  board.onBootComplete();
}

void loop() {
  the_mesh.loop();
  sensors.loop();
#ifdef DISPLAY_CLASS
  ui_task.loop();
#endif
  rtc_clock.tick();
#ifdef ESP32
  // Cheap early-return when the scanner is idle.
  FlockYouScanner::tick(millis());
#endif

#if defined(ESP32) && (ENV_INCLUDE_GPS == 1)
  // Poll GPS at ~1 Hz for the track logger. The tracker applies its own
  // distance/heartbeat filter, so most ticks are no-ops. Config is pushed
  // in each tick so user pref changes (via SET_CUSTOM_VAR) take effect
  // without a reboot.
  static uint32_t gps_next_pump_ms = 0;
  uint32_t now_ms = millis();
  if ((int32_t)(now_ms - gps_next_pump_ms) >= 0) {
    gps_next_pump_ms = now_ms + 1000;
    const NodePrefs* p = the_mesh.getNodePrefs();
    gps_tracker.setConfig(p->gps_log_enabled, p->gps_log_dist_m, p->gps_log_heartbeat_s);
    LocationProvider* loc = sensors.getLocationProvider();
    if (p->gps_log_enabled && loc && loc->isValid()) {
      long raw_lat  = loc->getLatitude();
      long raw_lon  = loc->getLongitude();
      long raw_crs  = loc->getCourse();       // 1/1000 deg, or LONG_MIN
      long raw_spd  = loc->getSpeed();        // knots × 1000, or LONG_MIN
      uint32_t ts   = rtc_clock.getCurrentTime();
      double lat    = (double)raw_lat / 1e6;
      double lon    = (double)raw_lon / 1e6;
      uint16_t crs  = (raw_crs == LONG_MIN) ? 0
                        : (uint16_t)((raw_crs / 1000) % 360);
      uint32_t kph  = (raw_spd == LONG_MIN) ? 0
                        : (uint32_t)((raw_spd * 1852L + 500000L) / 1000000L);
      uint8_t kph8  = (kph > 255) ? 255 : (uint8_t)kph;
      gps_tracker.onFix(ts, lat, lon, kph8, crs);
    }
  }
#endif

  if (!the_mesh.hasPendingWork()) {
#if defined(NRF52_PLATFORM)
    board.sleep(0); // nrf ignores seconds param, sleeps whenever possible
#endif
  }

#if defined(ESP32) && defined(WIFI_SSID)
  // Safely attempt to reconnect every 10 seconds if flagged
  if (wifi_needs_reconnect && (millis() - last_wifi_reconnect_attempt > 10000)) {
    WIFI_DEBUG_PRINTLN("Attempting manual WiFi reconnect...");
    WiFi.disconnect();
    WiFi.reconnect();
    last_wifi_reconnect_attempt = millis();
  }
#endif
}
