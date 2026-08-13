#include "UITask.h"
#include <helpers/TxtDataHelpers.h>
#include <helpers/ui/BatteryGauge.h>
#include "../MyMesh.h"
#include "target.h"
#ifdef WIFI_SSID
  #include <WiFi.h>
#endif
#ifdef ESP32
  // Defined in MyMesh.cpp; shared sink for the UI toggle path.
  extern void onFlockYouDetection(const FlockYouScanner::Detection &d);
#endif
// Defined in main.cpp; SPIFFS-backed DataStore reused for the SHUTDOWN
// page's storage usage bar.
extern DataStore store;

#ifndef AUTO_OFF_MILLIS
  #define AUTO_OFF_MILLIS     15000   // 15 seconds
#endif
#define BOOT_SCREEN_MILLIS   3000   // 3 seconds

#ifdef PIN_STATUS_LED
#define LED_ON_MILLIS     20
#define LED_ON_MSG_MILLIS 200
#define LED_CYCLE_MILLIS  4000
#endif

#define LONG_PRESS_MILLIS   1200

#ifndef UI_RECENT_LIST_SIZE
  #define UI_RECENT_LIST_SIZE 4
#endif

#if UI_HAS_JOYSTICK
  #define PRESS_LABEL "press Enter"
#else
  #define PRESS_LABEL "long press"
#endif

#include "icons.h"

class SplashScreen : public UIScreen {
  UITask* _task;
  unsigned long dismiss_after;
  char _version_info[12];

public:
  SplashScreen(UITask* task) : _task(task) {
    // strip off dash and commit hash by changing dash to null terminator
    // e.g: v1.2.3-abcdef -> v1.2.3
    const char *ver = FIRMWARE_VERSION;
    const char *dash = strchr(ver, '-');

    int len = dash ? dash - ver : strlen(ver);
    if (len >= sizeof(_version_info)) len = sizeof(_version_info) - 1;
    memcpy(_version_info, ver, len);
    _version_info[len] = 0;

    dismiss_after = millis() + BOOT_SCREEN_MILLIS;
  }

  int render(DisplayDriver& display) override {
    // meshcore logo
    display.setColor(DisplayDriver::BLUE);
    int logoWidth = 128;
    display.drawXbm((display.width() - logoWidth) / 2, 3, meshcore_logo, logoWidth, 13);

    // meshcore website
    const char* website = "https://meshcore.io";
    display.setColor(DisplayDriver::LIGHT);
    display.setTextSize(1);
    uint16_t websiteWidth = display.getTextWidth(website);
    display.setCursor((display.width() - websiteWidth) / 2, 22);
    display.print(website);

    // version info
    display.setColor(DisplayDriver::LIGHT);
    display.setTextSize(1);
    display.drawTextCentered(display.width()/2, 35, _version_info);

    display.setTextSize(1);
    display.drawTextCentered(display.width()/2, 48, FIRMWARE_BUILD_DATE);

    return 1000;
  }

  void poll() override {
    if (millis() >= dismiss_after) {
      _task->gotoHomeScreen();
    }
  }
};

class HomeScreen : public UIScreen {
  enum HomePage {
    FIRST,
    RECENT,
#if ENV_INCLUDE_GPS == 1
    GPS,
#endif
#ifdef ESP32
    FLOCKYOU,
#endif
#if UI_SENSORS_PAGE == 1
    SENSORS,
#endif
    RADIO,
    SHUTDOWN,
    Count    // keep as last
  };

  UITask* _task;
  mesh::RTCClock* _rtc;
  SensorManager* _sensors;
  NodePrefs* _node_prefs;
  uint8_t _page;
  bool _shutdown_init;
  AdvertPath recent[UI_RECENT_LIST_SIZE];
  // Channel utilization = delta airtime / delta wall-clock since the
  // previous render. On e-ink the ~5s render cadence smooths noisy
  // sub-second bursts naturally. _prev_airtime_ms=0 marks "first sample".
  uint32_t _prev_airtime = 0;
  uint32_t _prev_airtime_ms = 0;


  void renderBatteryIndicator(DisplayDriver& display, uint16_t batteryMilliVolts) {
    // OCV-curve lookup when the variant supplies OCV_ARRAY, linear scale
    // between BATT_MIN/MAX_MILLIVOLTS otherwise. Result already clamped
    // to [0, 100].
    int batteryPercentage = mesh::batteryPercentageFromMillivolts(batteryMilliVolts);

    // Icon lives inside the inverted top status bar — draw in DARK so
    // pixels punch through the LIGHT-filled bar (visible as paper/white
    // on the ink/black bar). Icon height shrunk to 8 to fit inside the
    // 12px bar with 2px padding above and below. Width 14 gives a 10px
    // inner fill area = 10% per pixel, one-to-one with the percentage.
    int iconWidth = 14;
    int iconHeight = 8;
    int iconX = display.width() - iconWidth - 5;
    int iconY = 2;
    display.setColor(DisplayDriver::DARK);

    // battery outline
    display.drawRect(iconX, iconY, iconWidth, iconHeight);

    // battery "cap"
    display.fillRect(iconX + iconWidth, iconY + (iconHeight / 4), 3, iconHeight / 2);

    // fill the battery based on the percentage
    int fillWidth = (batteryPercentage * (iconWidth - 4)) / 100;
    display.fillRect(iconX + 2, iconY + 2, fillWidth, iconHeight - 4);

    // show muted icon if buzzer is muted (also DARK for inverted look)
#ifdef PIN_BUZZER
    if (_task->isBuzzerQuiet()) {
      display.drawXbm(iconX - 9, iconY, muted_icon, 8, 8);
    }
#endif
  }

  CayenneLPP sensors_lpp;
  int sensors_nb = 0;
  bool sensors_scroll = false;
  int sensors_scroll_offset = 0;
  int next_sensors_refresh = 0;

  void refresh_sensors() {
    if (millis() > next_sensors_refresh) {
      sensors_lpp.reset();
      sensors_nb = 0;
      sensors_lpp.addVoltage(TELEM_CHANNEL_SELF, (float)board.getBattMilliVolts() / 1000.0f);
      sensors.querySensors(0xFF, sensors_lpp);
      LPPReader reader (sensors_lpp.getBuffer(), sensors_lpp.getSize());
      uint8_t channel, type;
      while(reader.readHeader(channel, type)) {
        reader.skipData(type);
        sensors_nb ++;
      }
      sensors_scroll = sensors_nb > UI_RECENT_LIST_SIZE;
#if AUTO_OFF_MILLIS > 0
      next_sensors_refresh = millis() + 5000; // refresh sensor values every 5 sec
#else
      next_sensors_refresh = millis() + 60000; // refresh sensor values every 1 min
#endif
    }
  }

public:
  HomeScreen(UITask* task, mesh::RTCClock* rtc, SensorManager* sensors, NodePrefs* node_prefs)
     : _task(task), _rtc(rtc), _sensors(sensors), _node_prefs(node_prefs), _page(0),
       _shutdown_init(false), sensors_lpp(200) {  }

  void poll() override {
    if (_shutdown_init && !_task->isButtonPressed()) {  // must wait for USR button to be released
      _task->shutdown();
    }
  }

  int render(DisplayDriver& display) override {
    char tmp[80];

    // Inverted status bar — ink-filled rect across the top with node
    // name (left) and battery indicator (right) punched through in DARK
    // pixels for a "polished" light-on-dark look. Bar height 12px fits
    // 8px text with 2px padding above and below.
    const int STATUS_BAR_H = 12;
    display.setColor(DisplayDriver::LIGHT);
    display.fillRect(0, 0, display.width(), STATUS_BAR_H);

    // node name
    display.setTextSize(1);
    display.setColor(DisplayDriver::DARK);
    char filtered_name[sizeof(_node_prefs->node_name)];
    display.translateUTF8ToBlocks(filtered_name, _node_prefs->node_name, sizeof(filtered_name));
    // y=0 rather than y=2 — the display's y-scaling nudges characters
    // down enough that a top-anchored cursor centres visually in the bar.
    display.setCursor(2, 0);
    display.print(filtered_name);

    // battery indicator (draws in DARK too — see the method)
    renderBatteryIndicator(display, _task->getBattMilliVolts());

    // Page-indicator dots moved to the bottom of the screen (was y=14
    // just below the status area). Frees the top and gives each page's
    // main content the full vertical space below the status bar.
    // Non-current dots bumped from 1x1 to 2x2 — a single pixel is
    // basically invisible on the e-ink at its 1.5625x scaling.
    // Current-page dot stays at 3x3 filled for a clear visual pop.
    display.setColor(DisplayDriver::LIGHT);
    int y = display.height() - 3;
    int x = display.width() / 2 - 5 * (HomePage::Count-1);
    for (uint8_t i = 0; i < HomePage::Count; i++, x += 10) {
      if (i == _page) {
        display.fillRect(x-2, y-2, 4, 4);
      } else {
        display.fillRect(x-1, y-1, 2, 2);
      }
    }

    if (_page == HomePage::FIRST) {
      display.setColor(DisplayDriver::YELLOW);
      display.setTextSize(2);
      sprintf(tmp, "MSG: %d", _task->getMsgCount());
      display.drawTextCentered(display.width() / 2, 20, tmp);

      #ifdef WIFI_SSID
        IPAddress ip = WiFi.localIP();
        snprintf(tmp, sizeof(tmp), "IP: %d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
        display.setTextSize(1);
        display.drawTextCentered(display.width() / 2, 54, tmp);
      #endif

      // BT/connection status — one small textSize-1 line at a fixed
      // position regardless of state. Long-press on this page toggles
      // BT (see handleInput below); the previous separate BLUETOOTH
      // page has been folded into this one.
      display.setTextSize(1);
      if (!_task->isSerialEnabled()) {
        display.setColor(DisplayDriver::RED);
        display.drawTextCentered(display.width() / 2, 43, "<bluetooth off>");
      } else if (_task->hasConnection()) {
        display.setColor(DisplayDriver::GREEN);
        display.drawTextCentered(display.width() / 2, 43, "<connected>");
      } else if (the_mesh.getBLEPin() != 0) {
        display.setColor(DisplayDriver::RED);
        sprintf(tmp, "<pin: %d>", the_mesh.getBLEPin());
        display.drawTextCentered(display.width() / 2, 43, tmp);
      }
    } else if (_page == HomePage::RECENT) {
      the_mesh.getRecentlyHeard(recent, UI_RECENT_LIST_SIZE);
      display.setColor(DisplayDriver::GREEN);
      int y = 20;
      for (int i = 0; i < UI_RECENT_LIST_SIZE; i++, y += 11) {
        auto a = &recent[i];
        if (a->name[0] == 0) continue;  // empty slot
        int secs = _rtc->getCurrentTime() - a->recv_timestamp;
        if (secs < 60) {
          sprintf(tmp, "%ds", secs);
        } else if (secs < 60*60) {
          sprintf(tmp, "%dm", secs / 60);
        } else {
          sprintf(tmp, "%dh", secs / (60*60));
        }

        int timestamp_width = display.getTextWidth(tmp);
        int max_name_width = display.width() - timestamp_width - 1;

        char filtered_recent_name[sizeof(a->name)];
        display.translateUTF8ToBlocks(filtered_recent_name, a->name, sizeof(filtered_recent_name));
        display.drawTextEllipsized(0, y, max_name_width, filtered_recent_name);
        display.setCursor(display.width() - timestamp_width - 1, y);
        display.print(tmp);
      }
    } else if (_page == HomePage::RADIO) {
      display.setColor(DisplayDriver::LIGHT);
      display.setTextSize(1);

      // --- Channel utilization bar ---
      // total_air_time (Dispatcher.cpp:88) is TX-only; rx_air_time is
      // RX-only. Sum = total channel-busy time observed by this node.
      // Percentage is the delta since the last render divided by the
      // wall-clock delta.
      uint32_t airtime_now = the_mesh.getTotalAirTime() + the_mesh.getReceiveAirTime();
      uint32_t now_ms = millis();
      int chan_util_pct = 0;
      if (_prev_airtime_ms != 0) {
        uint32_t delta_air = airtime_now - _prev_airtime;
        uint32_t delta_ms  = now_ms - _prev_airtime_ms;
        if (delta_ms > 0) {
          chan_util_pct = (int)((delta_air * 100) / delta_ms);
          if (chan_util_pct > 100) chan_util_pct = 100;
          if (chan_util_pct < 0)   chan_util_pct = 0;
        }
      }
      _prev_airtime    = airtime_now;
      _prev_airtime_ms = now_ms;

      int y = 16;
      display.drawTextLeftAlign(0, y, "ChanUtil");
      // Bar sized to fit between the label and the percentage suffix.
      // 1px extra padding above (bar_y = y+2) and taller (10px) to give
      // the bar visual weight against the label text on either side.
      const int bar_x = 52;
      const int bar_y = y + 2;
      const int bar_w = 48;
      const int bar_h = 10;
      display.drawRect(bar_x, bar_y, bar_w, bar_h);
      int fill_w = (chan_util_pct * (bar_w - 2)) / 100;
      display.fillRect(bar_x + 1, bar_y + 1, fill_w, bar_h - 2);
      sprintf(tmp, "%d%%", chan_util_pct);
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      // --- Radio detail rows (left label / right value, one per line) ---
      // 8px padding after the ChanUtil row (bar ends at y=27, first row
      // at y=36 = 8px gap). Row spacing 11 = 8px font + 3px separation.
      y = 36;
      display.drawTextLeftAlign(0, y, "Freq");
      sprintf(tmp, "%.3f", _node_prefs->freq);
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      y += 11;
      display.drawTextLeftAlign(0, y, "Spreading Factor");
      sprintf(tmp, "%d", _node_prefs->sf);
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      y += 11;
      display.drawTextLeftAlign(0, y, "Bandwidth");
      sprintf(tmp, "%.2f", _node_prefs->bw);
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      y += 11;
      display.drawTextLeftAlign(0, y, "Coding Rate");
      sprintf(tmp, "%d", _node_prefs->cr);
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      y += 11;
      display.drawTextLeftAlign(0, y, "TX Power");
      sprintf(tmp, "%d dBm", _node_prefs->tx_power_dbm);
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      y += 11;
      display.drawTextLeftAlign(0, y, "Noise Floor");
      sprintf(tmp, "%d", radio_driver.getNoiseFloor());
      display.drawTextRightAlign(display.width() - 1, y, tmp);
#if ENV_INCLUDE_GPS == 1
    } else if (_page == HomePage::GPS) {
      LocationProvider* nmea = sensors.getLocationProvider();
      bool gps_state = _task->getGPSState();

      // Big centred header — GPS OFF when disabled by EITHER the sw
      // preference or the hw switch (both must be on for GPS to run),
      // else NO FIX / NO BEARING / cardinal in priority order. Mirrors
      // the MSG (FIRST page) and Visible (FLOCKYOU page) style.
      bool gps_enabled = gps_state;
#ifdef PIN_GPS_SWITCH
      // Hardware switch overrides — LOW read means the physical switch
      // is disabling GPS regardless of the software preference.
      if (gps_enabled && digitalRead(PIN_GPS_SWITCH) == 0) {
        gps_enabled = false;
      }
#endif
      const char *header;
      if (!gps_enabled) {
        header = "GPS OFF";
      } else if (nmea == NULL || !nmea->isValid()) {
        header = "NO FIX";
      } else {
        long course_mdeg = nmea->getCourse();
        if (course_mdeg == LONG_MIN) {
          header = "NO BEARING";
        } else {
          long course_deg = course_mdeg / 1000;
          static const char *CARDINAL[] = {"N", "NE", "E", "SE",
                                           "S", "SW", "W", "NW"};
          int idx = (int)(((course_deg + 23) / 45) % 8);
          if (idx < 0) idx += 8;
          header = CARDINAL[idx];
        }
      }
      display.setColor(DisplayDriver::YELLOW);
      display.setTextSize(2);
      display.drawTextCentered(display.width() / 2, 20, header);

      // Field list below the header.
      display.setTextSize(1);
      display.setColor(DisplayDriver::LIGHT);

      // GPS on/off state — hw/sw override annotated when the physical
      // switch and the software preference disagree.
      int y = 42;
      display.drawTextLeftAlign(0, y, "GPS");
      const char* state_txt;
#ifdef PIN_GPS_SWITCH
      bool hw_gps_state = digitalRead(PIN_GPS_SWITCH);
      if (gps_state != hw_gps_state) {
        state_txt = gps_state ? "OFF (HW)" : "OFF (SW)";
      } else {
        state_txt = gps_state ? "ON" : "OFF";
      }
#else
      state_txt = gps_state ? "ON" : "OFF";
#endif
      display.drawTextRightAlign(display.width() - 1, y, state_txt);

      if (nmea == NULL) {
        y += 11;
        display.drawTextLeftAlign(0, y, "Can't access GPS");
      } else {
        y += 11;
        display.drawTextLeftAlign(0, y, "Satellites");
        sprintf(tmp, "%d", nmea->satellitesCount());
        display.drawTextRightAlign(display.width() - 1, y, tmp);

        y += 11;
        display.drawTextLeftAlign(0, y, "Latitude");
        sprintf(tmp, "%.4f", nmea->getLatitude() / 1000000.);
        display.drawTextRightAlign(display.width() - 1, y, tmp);

        y += 11;
        display.drawTextLeftAlign(0, y, "Longitude");
        sprintf(tmp, "%.4f", nmea->getLongitude() / 1000000.);
        display.drawTextRightAlign(display.width() - 1, y, tmp);

        y += 11;
        display.drawTextLeftAlign(0, y, "Altitude");
        sprintf(tmp, "%.2f m", nmea->getAltitude() / 1000.);
        display.drawTextRightAlign(display.width() - 1, y, tmp);

        // Speed from NMEA RMC. MicroNMEA stores as knots × 1000; convert
        // to mph (× 1.15078). LONG_MIN treated as 0.0 mph so the row
        // formatting stays consistent (value + unit) at all times.
        y += 11;
        display.drawTextLeftAlign(0, y, "Speed");
        long speed_raw = nmea->getSpeed();
        double speed_mph = (speed_raw == LONG_MIN)
            ? 0.0
            : (speed_raw / 1000.) * 1.15078;
        sprintf(tmp, "%.1f mph", speed_mph);
        display.drawTextRightAlign(display.width() - 1, y, tmp);
      }
#endif
#if UI_SENSORS_PAGE == 1
    } else if (_page == HomePage::SENSORS) {
      int y = 18;
      refresh_sensors();
      char buf[30];
      char name[30];
      LPPReader r(sensors_lpp.getBuffer(), sensors_lpp.getSize());

      for (int i = 0; i < sensors_scroll_offset; i++) {
        uint8_t channel, type;
        r.readHeader(channel, type);
        r.skipData(type);
      }

      for (int i = 0; i < (sensors_scroll?UI_RECENT_LIST_SIZE:sensors_nb); i++) {
        uint8_t channel, type;
        if (!r.readHeader(channel, type)) { // reached end, reset
          r.reset();
          r.readHeader(channel, type);
        }

        display.setCursor(0, y);
        float v;
        switch (type) {
          case LPP_GPS: // GPS
            float lat, lon, alt;
            r.readGPS(lat, lon, alt);
            strcpy(name, "gps"); sprintf(buf, "%.4f %.4f", lat, lon);
            break;
          case LPP_VOLTAGE:
            r.readVoltage(v);
            strcpy(name, "voltage"); sprintf(buf, "%6.2f", v);
            break;
          case LPP_CURRENT:
            r.readCurrent(v);
            strcpy(name, "current"); sprintf(buf, "%.3f", v);
            break;
          case LPP_TEMPERATURE:
            r.readTemperature(v);
            strcpy(name, "temperature"); sprintf(buf, "%.2f", v);
            break;
          case LPP_RELATIVE_HUMIDITY:
            r.readRelativeHumidity(v);
            strcpy(name, "humidity"); sprintf(buf, "%.2f", v);
            break;
          case LPP_BAROMETRIC_PRESSURE:
            r.readPressure(v);
            strcpy(name, "pressure"); sprintf(buf, "%.2f", v);
            break;
          case LPP_ALTITUDE:
            r.readAltitude(v);
            strcpy(name, "altitude"); sprintf(buf, "%.0f", v);
            break;
          case LPP_POWER:
            r.readPower(v);
            strcpy(name, "power"); sprintf(buf, "%6.2f", v);
            break;
          default:
            r.skipData(type);
            strcpy(name, "unk"); sprintf(buf, "");
        }
        display.setCursor(0, y);
        display.print(name);
        display.setCursor(
          display.width()-display.getTextWidth(buf)-1, y
        );
        display.print(buf);
        y = y + 12;
      }
      if (sensors_scroll) sensors_scroll_offset = (sensors_scroll_offset+1)%sensors_nb;
      else sensors_scroll_offset = 0;
#endif
#ifdef ESP32
    } else if (_page == HomePage::FLOCKYOU) {
      bool running = FlockYouScanner::isRunning();

      // Big centred "Visible: N" header — mirrors the MSG count style on
      // the FIRST home page. Approximates "how many Flock cameras are
      // within earshot right now" (MACs currently in the 5s cooldown).
      display.setColor(DisplayDriver::YELLOW);
      display.setTextSize(2);
      sprintf(tmp, "Visible: %u",
              (unsigned)FlockYouScanner::dedupeActiveCount(millis()));
      display.drawTextCentered(display.width() / 2, 20, tmp);

      // Field list below the header.
      display.setTextSize(1);
      const char *status_txt;
      if (!running) {
        status_txt = "OFF";
      } else {
        // SNIFF HIGH when BT is off (WiFi gets radio priority for max
        // probe capture); SNIFF LOW when BT is up (we cede time to keep
        // the phone link alive).
        status_txt = _task->isSerialEnabled() ? "SNIFF LOW" : "SNIFF HIGH";
      }

      int y = 42;
      display.setColor(DisplayDriver::LIGHT);
      display.drawTextLeftAlign(0, y, "FlockYou");
      display.setColor(running ? DisplayDriver::GREEN : DisplayDriver::RED);
      display.drawTextRightAlign(display.width() - 1, y, status_txt);

      y += 11;
      display.setColor(DisplayDriver::LIGHT);
      display.drawTextLeftAlign(0, y, "Channel");
      sprintf(tmp, "%u", (unsigned)FlockYouScanner::currentChannel());
      display.drawTextRightAlign(display.width() - 1, y, tmp);

      y += 11;
      display.drawTextLeftAlign(0, y, "Detections");
      sprintf(tmp, "%u", (unsigned)FlockYouScanner::detectionCount());
      display.drawTextRightAlign(display.width() - 1, y, tmp);
#endif
    } else if (_page == HomePage::SHUTDOWN) {
      display.setColor(DisplayDriver::GREEN);
      display.setTextSize(1);
      if (_shutdown_init) {
        display.drawTextCentered(display.width() / 2, 34, "hibernating...");
      } else {
        display.drawXbm((display.width() - 32) / 2, 18, power_icon, 32, 32);

        // Heap and storage usage bars — match the RADIO ChanUtil bar
        // styling for visual consistency. Both show USED percentage.
        display.setColor(DisplayDriver::LIGHT);
        const int bar_x = 52;
        const int bar_w = 48;
        const int bar_h = 10;

        int y = 54;
#ifdef ESP32
        {
          uint32_t total = ESP.getHeapSize();
          uint32_t used_pct = (total > 0)
              ? ((total - ESP.getFreeHeap()) * 100) / total : 0;
          display.drawTextLeftAlign(0, y, "Heap");
          display.drawRect(bar_x, y + 2, bar_w, bar_h);
          int fill_w = ((int)used_pct * (bar_w - 2)) / 100;
          display.fillRect(bar_x + 1, y + 3, fill_w, bar_h - 2);
          sprintf(tmp, "%u%%", (unsigned)used_pct);
          display.drawTextRightAlign(display.width() - 1, y, tmp);
        }
#endif

        y = 66;
        {
          uint32_t used  = store.getStorageUsedKb();
          uint32_t total = store.getStorageTotalKb();
          uint32_t used_pct = (total > 0) ? (used * 100) / total : 0;
          display.drawTextLeftAlign(0, y, "Storage");
          display.drawRect(bar_x, y + 2, bar_w, bar_h);
          int fill_w = ((int)used_pct * (bar_w - 2)) / 100;
          display.fillRect(bar_x + 1, y + 3, fill_w, bar_h - 2);
          sprintf(tmp, "%u%%", (unsigned)used_pct);
          display.drawTextRightAlign(display.width() - 1, y, tmp);
        }

      }
    }
    return 5000;   // next render after 5000 ms
  }

  bool handleInput(char c) override {
    if (c == KEY_LEFT || c == KEY_PREV) {
      _page = (_page + HomePage::Count - 1) % HomePage::Count;
      return true;
    }
    if (c == KEY_NEXT || c == KEY_RIGHT) {
      _page = (_page + 1) % HomePage::Count;
      if (_page == HomePage::RECENT) {
        _task->showAlert("Recent adverts", 800);
      }
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::FIRST) {
      // BT toggle folded into FIRST — status line under "MSG: N"
      // reflects the new state on the next render tick.
      if (_task->isSerialEnabled()) {
        _task->disableSerial();
      } else {
        _task->enableSerial();
      }
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::RECENT) {
      // Long-press on RECENT sends a self-advert (previously the
      // dedicated ADVERT page's action; that page has been folded in
      // here for semantic fit — both surfaces are about mesh presence).
      _task->notify(UIEventType::ack);
      if (the_mesh.advert()) {
        _task->showAlert("Advert sent!", 1000);
      } else {
        _task->showAlert("Advert failed..", 1000);
      }
      return true;
    }
#if ENV_INCLUDE_GPS == 1
    if (c == KEY_ENTER && _page == HomePage::GPS) {
      _task->toggleGPS();
      return true;
    }
#endif
#if UI_SENSORS_PAGE == 1
    if (c == KEY_ENTER && _page == HomePage::SENSORS) {
      _task->toggleGPS();
      next_sensors_refresh=0;
      return true;
    }
#endif
#ifdef ESP32
    if (c == KEY_ENTER && _page == HomePage::FLOCKYOU) {
      if (FlockYouScanner::isRunning()) {
        FlockYouScanner::stop();
        _task->flockLedBurst();
        _task->showAlert("FlockYou: OFF", 800);
      } else {
        FlockYouScanner::CoexBias bias = _task->isSerialEnabled()
            ? FlockYouScanner::CoexBias::PREFER_BT
            : FlockYouScanner::CoexBias::PREFER_WIFI;
        if (FlockYouScanner::start(&onFlockYouDetection, bias)) {
          _task->notedFlockCoexBias(bias);   // seed poller so we don't re-set on first tick
          _task->notify(UIEventType::ack);
          _task->flockLedBurst();
          _task->showAlert("FlockYou: SCANNING", 800);
        } else {
          _task->showAlert("FlockYou start FAIL", 1000);
        }
      }
      return true;
    }
#endif
    if (c == KEY_ENTER && _page == HomePage::SHUTDOWN) {
      _shutdown_init = true;  // need to wait for button to be released
      return true;
    }
    return false;
  }

  // Per-page triple-click handler. Returns true if the gesture was consumed
  // (UITask::handleTripleClick then skips its default buzzer-quiet toggle).
  bool onTripleClick() {
#ifdef ESP32
    // Triple-click on FLOCKYOU page clears the persisted detection history
    // (both in-memory table and the SPIFFS session file). Safe to call
    // while scanning — clearHistory() also wipes the dedupe cooldown so
    // any in-flight MAC will re-fire cleanly as new.
    if (_page == HomePage::FLOCKYOU) {
      FlockYouScanner::clearHistory();
      _task->notify(UIEventType::ack);
      _task->showAlert("FlockYou cleared", 1000);
      return true;
    }
#endif
    return false;
  }
};

class MsgPreviewScreen : public UIScreen {
  UITask* _task;
  mesh::RTCClock* _rtc;

  struct MsgEntry {
    uint32_t timestamp;
    char origin[62];
    char msg[78];
  };
  #define MAX_UNREAD_MSGS   32
  int num_unread;
  int head = MAX_UNREAD_MSGS - 1; // index of latest unread message
  MsgEntry unread[MAX_UNREAD_MSGS];

public:
  MsgPreviewScreen(UITask* task, mesh::RTCClock* rtc) : _task(task), _rtc(rtc) { num_unread = 0; }

  void addPreview(uint8_t path_len, const char* from_name, const char* msg) {
    head = (head + 1) % MAX_UNREAD_MSGS;
    if (num_unread < MAX_UNREAD_MSGS) num_unread++;

    auto p = &unread[head];
    p->timestamp = _rtc->getCurrentTime();
    if (path_len == 0xFF) {
      sprintf(p->origin, "(D) %s:", from_name);
    } else {
      sprintf(p->origin, "(%d) %s:", (uint32_t) path_len, from_name);
    }
    StrHelper::strncpy(p->msg, msg, sizeof(p->msg));
  }

  int render(DisplayDriver& display) override {
    char tmp[16];
    display.setCursor(0, 0);
    display.setTextSize(1);
    display.setColor(DisplayDriver::GREEN);
    sprintf(tmp, "Unread: %d", num_unread);
    display.print(tmp);

    auto p = &unread[head];

    int secs = _rtc->getCurrentTime() - p->timestamp;
    if (secs < 60) {
      sprintf(tmp, "%ds", secs);
    } else if (secs < 60*60) {
      sprintf(tmp, "%dm", secs / 60);
    } else {
      sprintf(tmp, "%dh", secs / (60*60));
    }
    display.setCursor(display.width() - display.getTextWidth(tmp) - 2, 0);
    display.print(tmp);

    display.drawRect(0, 11, display.width(), 1);  // horiz line

    display.setCursor(0, 14);
    display.setColor(DisplayDriver::YELLOW);
    char filtered_origin[sizeof(p->origin)];
    display.translateUTF8ToBlocks(filtered_origin, p->origin, sizeof(filtered_origin));
    display.print(filtered_origin);

    display.setCursor(0, 25);
    display.setColor(DisplayDriver::LIGHT);
    char filtered_msg[sizeof(p->msg)];
    display.translateUTF8ToBlocks(filtered_msg, p->msg, sizeof(filtered_msg));
    display.printWordWrap(filtered_msg, display.width());

#if AUTO_OFF_MILLIS==0 // probably e-ink
    return 10000; // 10 s
#else
    return 1000;  // next render after 1000 ms
#endif
  }

  bool handleInput(char c) override {
    if (c == KEY_NEXT || c == KEY_RIGHT) {
      head = (head + MAX_UNREAD_MSGS - 1) % MAX_UNREAD_MSGS;
      num_unread--;
      if (num_unread == 0) {
        _task->gotoHomeScreen();
      }
      return true;
    }
    if (c == KEY_ENTER) {
      num_unread = 0;  // clear unread queue
      _task->gotoHomeScreen();
      return true;
    }
    return false;
  }
};

void UITask::begin(DisplayDriver* display, SensorManager* sensors, NodePrefs* node_prefs) {
  _display = display;
  _sensors = sensors;
  _auto_off = millis() + AUTO_OFF_MILLIS;

#if defined(EXP_PIN_LED_ENABLE) && defined(EXP_PIN_LED_RED)
  // Assert the LED power gate HIGH (OR-arranged with VBUS) so the LED
  // rail is always powered. Leave the red-LED pin itself as INPUT so
  // the M5's hardware charging circuit fully owns visible behaviour:
  // blink while charging, solid when charged, dim on battery. We tried
  // OUTPUT control but pin 3 acts as an additive current source only —
  // can't turn the LED fully off without also killing pin 2 (which
  // powers the blue LED via the same rail), so hardware control is the
  // best signalling surface we have here.
  expander.pinMode(EXP_PIN_LED_ENABLE, OUTPUT);
  expander.digitalWrite(EXP_PIN_LED_ENABLE, HIGH);
  expander.pinMode(EXP_PIN_LED_RED, INPUT);
#endif

#if defined(PIN_USER_BTN)
  user_btn.begin();
#endif
#if defined(PIN_USER_BTN_ANA)
  analog_btn.begin();
#endif
#if defined(BACKLIGHT_BTN)
  _backlight_btn.begin();
#endif

  _node_prefs = node_prefs;

  if (_display != NULL) {
    _display->turnOn();
  }

#ifdef PIN_BUZZER
  buzzer.begin();
  buzzer.quiet(_node_prefs->buzzer_quiet);
  buzzer.startup();
#endif

#ifdef PIN_VIBRATION
  vibration.begin();
#endif

  ui_started_at = millis();
  _alert_expiry = 0;

  splash = new SplashScreen(this);
  HomeScreen* hs = new HomeScreen(this, &rtc_clock, sensors, node_prefs);
  home = hs;
  homeScreen = hs;   // concrete pointer for page-specific handlers
  msg_preview = new MsgPreviewScreen(this, &rtc_clock);
  setCurrScreen(splash);
}

void UITask::showAlert(const char* text, int duration_millis) {
  strcpy(_alert, text);
  _alert_expiry = millis() + duration_millis;
}

void UITask::notify(UIEventType t) {
#if defined(PIN_BUZZER)
switch(t){
  case UIEventType::contactMessage:
    // gemini's pick
    buzzer.play("MsgRcv3:d=4,o=6,b=200:32e,32g,32b,16c7");
    break;
  case UIEventType::channelMessage:
    buzzer.play("kerplop:d=16,o=6,b=120:32g#,32c#");
    break;
  case UIEventType::ack:
    buzzer.play("ack:d=32,o=8,b=120:c");
    break;
  case UIEventType::flockDetect:
    // Ascending two-note chirp: B6 (~1976 Hz) then F7 (~2794 Hz), matching
    // the upstream flock-you newDetectChirp (2000 Hz → 2800 Hz sweep).
    buzzer.play("fyDetect:d=32,o=6,b=150:b,p,f7");
    break;
  case UIEventType::roomMessage:
  case UIEventType::newContactMessage:
  case UIEventType::none:
  default:
    break;
}
#endif

#ifdef PIN_VIBRATION
  // Trigger vibration for all UI events except none
  if (t != UIEventType::none) {
    vibration.trigger();
  }
#endif
}


void UITask::msgRead(int msgcount) {
  _msgcount = msgcount;
  if (msgcount == 0) {
    gotoHomeScreen();
  }
}

void UITask::newMsg(uint8_t path_len, const char* from_name, const char* text, int msgcount) {
  _msgcount = msgcount;

  ((MsgPreviewScreen *) msg_preview)->addPreview(path_len, from_name, text);
  setCurrScreen(msg_preview);

  if (_display != NULL) {
    if (!_display->isOn() && !hasConnection()) {
      _display->turnOn();
    }
    if (_display->isOn()) {
    _auto_off = millis() + AUTO_OFF_MILLIS;  // extend the auto-off timer
    _next_refresh = 100;  // trigger refresh
    }
  }
}

void UITask::userLedHandler() {
#ifdef PIN_STATUS_LED
  int cur_time = millis();
  if (cur_time > next_led_change) {
    if (led_state == 0) {
      led_state = 1;
      if (_msgcount > 0) {
        last_led_increment = LED_ON_MSG_MILLIS;
      } else {
        last_led_increment = LED_ON_MILLIS;
      }
      next_led_change = cur_time + last_led_increment;
    } else {
      led_state = 0;
      next_led_change = cur_time + LED_CYCLE_MILLIS - last_led_increment;
    }
    digitalWrite(PIN_STATUS_LED, led_state == LED_STATE_ON);
  }
#endif
}

void UITask::setCurrScreen(UIScreen* c) {
  curr = c;
  _next_refresh = 100;
}

void UITask::flockLedBurstTick() {
#ifdef EXP_PIN_LED
  if (!_flock_led_active) return;
  unsigned long now = millis();
  // Signed diff comparisons are wrap-safe across millis() rollover.
  if ((int32_t)(now - _flock_led_end_ms) >= 0) {
    expander.digitalWrite(EXP_PIN_LED, LOW);
    _flock_led_active = false;
    _flock_led_on = false;
    return;
  }
  if ((int32_t)(now - _flock_led_next_toggle) >= 0) {
    _flock_led_on = !_flock_led_on;
    expander.digitalWrite(EXP_PIN_LED, _flock_led_on ? HIGH : LOW);
    _flock_led_next_toggle = now + 250;
  }
#endif
}

void UITask::flockLedBurst() {
#ifdef EXP_PIN_LED
  unsigned long now = millis();
  _flock_led_end_ms = now + 1000;
  _flock_led_next_toggle = now;   // toggle immediately (starts ON)
  _flock_led_on = false;          // burst tick will flip to true
  _flock_led_active = true;
#endif
}

void UITask::flockDetected() {
  notify(UIEventType::flockDetect);
  flockLedBurst();
  _next_refresh = 0;              // refresh FlockYou page immediately if visible
}

void UITask::flockRepeatDetected() {
  flockLedBurst();
  _next_refresh = 0;
}

/*
  hardware-agnostic pre-shutdown activity should be done here
*/
void UITask::shutdown(bool restart){

  #ifdef PIN_BUZZER
  /* note: we have a choice here -
     we can do a blocking buzzer.loop() with non-deterministic consequences
     or we can set a flag and delay the shutdown for a couple of seconds
     while a non-blocking buzzer.loop() plays out in UITask::loop()
  */
  buzzer.shutdown();
  uint32_t buzzer_timer = millis(); // fail-safe shutdown
  while (buzzer.isPlaying() && (millis() - 2500) < buzzer_timer)
    buzzer.loop();

  #endif // PIN_BUZZER

  if (restart) {
    _board->reboot();
  } else {
    _display->turnOff();
    radio_driver.powerOff();
    _board->powerOff();
  }
}

bool UITask::isButtonPressed() const {
#ifdef PIN_USER_BTN
  return user_btn.isPressed();
#else
  return false;
#endif
}

void UITask::loop() {
  char c = 0;
#if UI_HAS_JOYSTICK
  int ev = user_btn.check();
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_ENTER);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_ENTER);  // REVISIT: could be mapped to different key code
  }
  ev = joystick_left.check();
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_LEFT);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_LEFT);
  }
  ev = joystick_right.check();
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_RIGHT);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_RIGHT);
  }
  ev = back_btn.check();
  if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
    c = handleTripleClick(KEY_SELECT);
  }
#elif defined(PIN_USER_BTN)
  int ev = user_btn.check();
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_NEXT);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_ENTER);
  } else if (ev == BUTTON_EVENT_DOUBLE_CLICK) {
    c = handleDoubleClick(KEY_PREV);
  } else if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
    c = handleTripleClick(KEY_SELECT);
  }
#endif
#if defined(PIN_USER_BTN_ANA)
  if (abs(millis() - _analogue_pin_read_millis) > 10) {
    int ev = analog_btn.check();
    if (ev == BUTTON_EVENT_CLICK) {
      c = checkDisplayOn(KEY_NEXT);
    } else if (ev == BUTTON_EVENT_LONG_PRESS) {
      c = handleLongPress(KEY_ENTER);
    } else if (ev == BUTTON_EVENT_DOUBLE_CLICK) {
      c = handleDoubleClick(KEY_PREV);
    } else if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
      c = handleTripleClick(KEY_SELECT);
    }
    _analogue_pin_read_millis = millis();
  }
#endif
#if defined(BACKLIGHT_BTN)
  // Backlight button does double duty: while held it lights the eink
  // frontlight (momentary), and triple-click toggles the buzzer-quiet
  // preference (previously the main user button's triple-click). Only
  // write to the backlight pin on state transitions so we don't spam
  // I2C on every loop iteration.
  {
    int bl_ev = _backlight_btn.check();
    if (bl_ev == BUTTON_EVENT_TRIPLE_CLICK) {
      toggleBuzzer();
    }
    bool bl_pressed = _backlight_btn.isPressed();
    if (bl_pressed != _backlight_on) {
      _backlight_on = bl_pressed;
#if defined(DISP_BACKLIGHT)
      digitalWrite(DISP_BACKLIGHT, bl_pressed);
#elif defined(EXP_PIN_BACKLIGHT)
      expander.digitalWrite(EXP_PIN_BACKLIGHT, bl_pressed);
#endif
    }
  }
#endif

  if (c != 0 && curr) {
    curr->handleInput(c);
    _auto_off = millis() + AUTO_OFF_MILLIS;   // extend auto-off timer
    _next_refresh = 100;  // trigger refresh
  }

  userLedHandler();
  flockLedBurstTick();

#ifdef ESP32
  // Poll BT state and push transitions to the scanner's coex bias. Cheap:
  // one compare per loop when scanner is idle, one esp_coex call on
  // transition. Only matters while scanner is running.
  if (FlockYouScanner::isRunning()) {
    FlockYouScanner::CoexBias bias = isSerialEnabled()
        ? FlockYouScanner::CoexBias::PREFER_BT
        : FlockYouScanner::CoexBias::PREFER_WIFI;
    if (bias != _flock_coex_bias) {
      FlockYouScanner::setCoexBias(bias);
      _flock_coex_bias = bias;
    }
  }
#endif

#ifdef PIN_BUZZER
  if (buzzer.isPlaying())  buzzer.loop();
#endif

  if (curr) curr->poll();

  if (_display != NULL && _display->isOn()) {
    if (millis() >= _next_refresh && curr) {
      _display->startFrame();
      int delay_millis = curr->render(*_display);
      if (millis() < _alert_expiry) {  // render alert popup
        _display->setTextSize(1);
        int y = _display->height() / 3;
        int p = _display->height() / 32;
        _display->setColor(DisplayDriver::DARK);
        _display->fillRect(p, y, _display->width() - p*2, y);
        _display->setColor(DisplayDriver::LIGHT);  // draw box border
        _display->drawRect(p, y, _display->width() - p*2, y);
        _display->drawTextCentered(_display->width() / 2, y + p*3, _alert);
        _next_refresh = _alert_expiry;   // will need refresh when alert is dismissed
      } else {
        _next_refresh = millis() + delay_millis;
      }
      _display->endFrame();
    }
#if AUTO_OFF_MILLIS > 0
#ifdef KEEP_DISPLAY_ON_USB
    // Opt-in: refresh the auto-off deadline while externally powered, so the
    // timer counts from the moment external power is removed. Off by default
    // because OLED panels burn in quickly; only enable for LCD targets or
    // where the display is replaceable.
    if (board.isExternalPowered()) {
      _auto_off = millis() + AUTO_OFF_MILLIS;
    }
#endif
    if (millis() > _auto_off) {
      _display->turnOff();
    }
#endif
  }

#ifdef PIN_VIBRATION
  vibration.loop();
#endif

#ifdef BATT_MIN_MILLIVOLTS
  // Graceful auto-shutdown when the pack reaches the "empty" voltage
  // (BATT_MIN_MILLIVOLTS — same value the gauge maps to 0 %). No low-
  // battery warning window: the icon showing empty IS the warning.
  // Only fires when isExternalPowered() returns false so USB-powered
  // use stays unaffected.
  if (millis() > next_batt_chck) {
    uint16_t milliVolts = getBattMilliVolts();
    if (milliVolts > 0 && milliVolts < BATT_MIN_MILLIVOLTS) {
      if(!board.isExternalPowered()) {
        if (_display != NULL) {
          _display->startFrame();
          _display->setTextSize(2);
          _display->setColor(DisplayDriver::RED);
          _display->drawTextCentered(_display->width() / 2, 20, "Low Battery.");
          _display->drawTextCentered(_display->width() / 2, 40, "Shutting Down!");
          _display->endFrame();
          if (_display->isEink() == false) { delay(3000); }
        }
        shutdown();
      }
    }
    next_batt_chck = millis() + 8000;
  }
#endif
}

char UITask::checkDisplayOn(char c) {
  if (_display != NULL) {
    if (!_display->isOn()) {
      _display->turnOn();   // turn display on and consume event
      c = 0;
    }
    _auto_off = millis() + AUTO_OFF_MILLIS;   // extend auto-off timer
    _next_refresh = 0;  // trigger refresh
  }
  return c;
}

char UITask::handleLongPress(char c) {
  if (millis() - ui_started_at < 8000) {   // long press in first 8 seconds since startup -> CLI/rescue
    the_mesh.enterCLIRescue();
    c = 0;   // consume event
  }
  return c;
}

char UITask::handleDoubleClick(char c) {
  MESH_DEBUG_PRINTLN("UITask: double-click triggered");
  checkDisplayOn(c);
  return c;
}

char UITask::handleTripleClick(char c) {
  MESH_DEBUG_PRINTLN("UITask: triple click triggered");
  checkDisplayOn(c);
  // Route to the current home page's per-page handler (currently only
  // FLOCKYOU uses this — to clear detection history). The global
  // buzzer-quiet toggle has moved to the backlight button's triple-
  // click, so no fallback here.
  if (curr == home && homeScreen) {
    homeScreen->onTripleClick();
  }
  c = 0;
  return c;
}

bool UITask::getGPSState() {
  if (_sensors != NULL) {
    int num = _sensors->getNumSettings();
    for (int i = 0; i < num; i++) {
      if (strcmp(_sensors->getSettingName(i), "gps") == 0) {
        return !strcmp(_sensors->getSettingValue(i), "1");
      }
    }
  }
  return false;
}

void UITask::toggleGPS() {
    if (_sensors != NULL) {
    // toggle GPS on/off
    int num = _sensors->getNumSettings();
    for (int i = 0; i < num; i++) {
      if (strcmp(_sensors->getSettingName(i), "gps") == 0) {
        if (strcmp(_sensors->getSettingValue(i), "1") == 0) {
          _sensors->setSettingValue("gps", "0");
          _node_prefs->gps_enabled = 0;
          notify(UIEventType::ack);
        } else {
          _sensors->setSettingValue("gps", "1");
          _node_prefs->gps_enabled = 1;
          notify(UIEventType::ack);
        }
        the_mesh.savePrefs();
        showAlert(_node_prefs->gps_enabled ? "GPS: Enabled" : "GPS: Disabled", 800);
        _next_refresh = 0;
        break;
      }
    }
  }
}

void UITask::toggleBuzzer() {
    // Toggle buzzer quiet mode
  #ifdef PIN_BUZZER
    if (buzzer.isQuiet()) {
      buzzer.quiet(false);
      notify(UIEventType::ack);
    } else {
      buzzer.quiet(true);
    }
    _node_prefs->buzzer_quiet = buzzer.isQuiet();
    the_mesh.savePrefs();
    showAlert(buzzer.isQuiet() ? "Buzzer: OFF" : "Buzzer: ON", 800);
    _next_refresh = 0;  // trigger refresh
  #endif
}
