#pragma once

#include <climits>

#include "Mesh.h"


class LocationProvider {
protected:
    bool _time_sync_needed = true;

public:
    virtual void syncTime() { _time_sync_needed = true; }
    virtual bool waitingTimeSync() { return _time_sync_needed; }
    virtual long getLatitude() = 0;
    virtual long getLongitude() = 0;
    virtual long getAltitude() = 0;
    virtual long satellitesCount() = 0;
    virtual bool isValid() = 0;
    virtual long getTimestamp() = 0;
    // Course over ground in thousandths of a degree, clockwise from
    // true north (0..359999). LONG_MIN when no course data is available
    // (e.g. stationary, NMEA source without RMC, or provider that
    // doesn't parse it). Non-abstract with a safe default so existing
    // subclasses don't have to opt in.
    virtual long getCourse() { return LONG_MIN; }
    // Speed over ground in NMEA source units (typically knots × 1000).
    // LONG_MIN when unavailable. Same default-safe rationale as above.
    virtual long getSpeed() { return LONG_MIN; }
    virtual void sendSentence(const char * sentence);
    virtual void reset() = 0;
    virtual void begin() = 0;
    virtual void stop() = 0;
    virtual void loop() = 0;
    virtual bool isEnabled() = 0;
};
