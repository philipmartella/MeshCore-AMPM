#pragma once

#include <MeshCore.h>
#include <helpers/ui/DisplayDriver.h>
#include <helpers/ui/UIScreen.h>
#include <helpers/SensorManager.h>
#include <helpers/BaseSerialInterface.h>
#include <Arduino.h>
#include <helpers/sensors/LPPDataHelpers.h>

#ifndef LED_STATE_ON
  #define LED_STATE_ON 1
#endif

#ifdef PIN_BUZZER
  #include <helpers/ui/buzzer.h>
#endif
#ifdef PIN_VIBRATION
  #include <helpers/ui/GenericVibration.h>
#endif
#if defined(BACKLIGHT_BTN)
  #include <helpers/ui/MomentaryButton.h>
#endif

#include "../AbstractUITask.h"
#include "../NodePrefs.h"
#ifdef ESP32
  #include "../FlockYouScanner.h"
#endif

class UITask : public AbstractUITask {
  DisplayDriver* _display;
  SensorManager* _sensors;
#ifdef PIN_BUZZER
  genericBuzzer buzzer;
#endif
#ifdef PIN_VIBRATION
  GenericVibration vibration;
#endif
  unsigned long _next_refresh, _auto_off;
  NodePrefs* _node_prefs;
  char _alert[80];
  unsigned long _alert_expiry;
  int _msgcount;
  unsigned long ui_started_at, next_batt_chck;
#if defined(BACKLIGHT_BTN)
  // Wrap PIN_BUTTON2 in a MomentaryButton so we can detect gestures
  // (specifically triple-click for the buzzer-quiet toggle) alongside
  // the momentary hold-to-light backlight behaviour. Reverse=true =
  // active-low (button reads LOW when pressed).
  MomentaryButton _backlight_btn{BACKLIGHT_BTN, 1000, true};
  bool _backlight_on = false;
#endif
#ifdef PIN_STATUS_LED
  int led_state = 0;
  int next_led_change = 0;
  int last_led_increment = 0;
#endif

#ifdef EXP_PIN_LED
  // One-shot LED burst state for FlockYou new-MAC detections. 250ms on/off
  // pattern for 1s, then LED returns to idle (OFF). Bool flag rather than a
  // sentinel timestamp so millis()=0 (rollover) doesn't look like "idle".
  bool _flock_led_active = false;
  unsigned long _flock_led_end_ms = 0;
  unsigned long _flock_led_next_toggle = 0;
  bool _flock_led_on = false;
#endif

#ifdef ESP32
  // Last coex bias we pushed to the FlockYou scanner. Polled from loop();
  // pushed to the scanner on any transition.
  FlockYouScanner::CoexBias _flock_coex_bias = FlockYouScanner::CoexBias::PREFER_BT;
#endif

#ifdef PIN_USER_BTN_ANA
  unsigned long _analogue_pin_read_millis = millis();
#endif

  UIScreen* splash;
  UIScreen* home;
  UIScreen* msg_preview;
  UIScreen* curr;
  // Concrete pointer to the home screen so handleTripleClick can call its
  // page-specific handler without a C-style cast from the UIScreen* base.
  // HomeScreen is defined in UITask.cpp (file-local); forward declare here.
  class HomeScreen* homeScreen = nullptr;

  void userLedHandler();
  void flockLedBurstTick();

  // Button action handlers
  char checkDisplayOn(char c);
  char handleLongPress(char c);
  char handleDoubleClick(char c);
  char handleTripleClick(char c);

  void setCurrScreen(UIScreen* c);

public:

  UITask(mesh::MainBoard* board, BaseSerialInterface* serial) : AbstractUITask(board, serial), _display(NULL), _sensors(NULL) {
    next_batt_chck = _next_refresh = 0;
    ui_started_at = 0;
    curr = NULL;
  }
  void begin(DisplayDriver* display, SensorManager* sensors, NodePrefs* node_prefs);

  void gotoHomeScreen() { setCurrScreen(home); }
  void showAlert(const char* text, int duration_millis);
  int  getMsgCount() const { return _msgcount; }
  bool hasDisplay() const { return _display != NULL; }
  bool isButtonPressed() const;

  bool isBuzzerQuiet() { 
#ifdef PIN_BUZZER
    return buzzer.isQuiet();
#else
    return true;
#endif
  }

  void toggleBuzzer();
  bool getGPSState();
  void toggleGPS();
  // Called from the FlockYou detection sink on a new-MAC hit. Chirps buzzer,
  // fires 1s LED burst, and forces an E-Ink refresh so the count updates.
  void flockDetected();
  // Repeat-hit variant: LED burst + E-Ink refresh, no buzzer. Same visual
  // acknowledgement as a new detection without the audible spam.
  void flockRepeatDetected();
  // Standalone 1s LED burst (250ms on/off). Used for scanner start/stop
  // events; also invoked internally by flockDetected()/flockRepeatDetected().
  void flockLedBurst();
#ifdef ESP32
  // Seed the coex-bias poller with the bias the caller just pushed to the
  // scanner, so we don't immediately re-push it on the next loop().
  void notedFlockCoexBias(FlockYouScanner::CoexBias bias) { _flock_coex_bias = bias; }
#endif


  // from AbstractUITask
  void msgRead(int msgcount) override;
  void newMsg(uint8_t path_len, const char* from_name, const char* text, int msgcount) override;
  void notify(UIEventType t = UIEventType::none) override;
  void loop() override;

  void shutdown(bool restart = false);
};
