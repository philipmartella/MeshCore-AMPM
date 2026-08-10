#pragma once

#include <helpers/BaseSerialInterface.h>

// Two-transport router. Forwards every BaseSerialInterface method to
// whichever child is currently enabled. Enable/disable semantics are
// mutually exclusive and reuse the existing BT on/off UX:
//   enable()  -> BT on:  BLE enabled,  USB disabled
//   disable() -> BT off: BLE disabled, USB enabled (implicit USB mode)
// Only one child is ever "listening" at a time, so no arbitration or
// double-reply logic is needed on the mesh side.
class RoutedSerialInterface : public BaseSerialInterface {
  BaseSerialInterface* _ble;
  BaseSerialInterface* _usb;

  BaseSerialInterface* active() const {
    if (_ble && _ble->isEnabled()) return _ble;
    if (_usb && _usb->isEnabled()) return _usb;
    return nullptr;
  }

public:
  RoutedSerialInterface(BaseSerialInterface* ble, BaseSerialInterface* usb)
    : _ble(ble), _usb(usb) {}

  void enable() override {
    if (_usb) _usb->disable();
    if (_ble) _ble->enable();
  }
  void disable() override {
    if (_ble) _ble->disable();
    if (_usb) _usb->enable();
  }
  // Reflects BT-on state so the UI keeps its existing semantics:
  // "isSerialEnabled()" == "bluetooth on"; false implies USB mode.
  bool isEnabled() const override {
    return _ble && _ble->isEnabled();
  }

  bool isConnected() const override {
    BaseSerialInterface* a = active();
    return a ? a->isConnected() : false;
  }
  bool isWriteBusy() const override {
    BaseSerialInterface* a = active();
    return a ? a->isWriteBusy() : false;
  }
  size_t writeFrame(const uint8_t src[], size_t len) override {
    BaseSerialInterface* a = active();
    return a ? a->writeFrame(src, len) : 0;
  }
  size_t checkRecvFrame(uint8_t dest[]) override {
    BaseSerialInterface* a = active();
    return a ? a->checkRecvFrame(dest) : 0;
  }
};
