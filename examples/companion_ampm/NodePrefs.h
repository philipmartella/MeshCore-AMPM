#pragma once
#include <cstdint> // For uint8_t, uint32_t

#define TELEM_MODE_DENY            0
#define TELEM_MODE_ALLOW_FLAGS     1     // use contact.flags
#define TELEM_MODE_ALLOW_ALL       2

#define ADVERT_LOC_NONE       0
#define ADVERT_LOC_SHARE      1

struct NodePrefs {  // persisted to file
  float airtime_factor;
  char node_name[32];
  float freq;
  uint8_t sf;
  uint8_t cr;
  uint8_t multi_acks;
  uint8_t manual_add_contacts;
  float bw;
  int8_t tx_power_dbm;
  uint8_t telemetry_mode_base;
  uint8_t telemetry_mode_loc;
  uint8_t telemetry_mode_env;
  float rx_delay_base;
  uint32_t ble_pin;
  uint8_t  advert_loc_policy;
  uint8_t  buzzer_quiet;
  uint8_t  gps_enabled;      // GPS enabled flag (0=disabled, 1=enabled)
  uint32_t gps_interval;     // GPS read interval in seconds
  uint8_t autoadd_config;    // bitmask for auto-add contacts config
  uint8_t rx_boosted_gain; // SX126x RX boosted gain mode (0=power saving, 1=boosted)
  uint8_t client_repeat;
  uint8_t path_hash_mode;    // which path mode to use when sending
  uint8_t autoadd_max_hops;  // 0 = no limit, 1 = direct (0 hops), N = up to N-1 hops (max 64)
  char default_scope_name[31];
  uint8_t default_scope_key[16];
  // -- Fields below appended for on-disk backward compatibility. loadPrefsInt
  // reads them at the tail; a shorter old file leaves whatever defaults were
  // set by resetPrefs() intact (file.read on EOF returns 0 and doesn't touch
  // the destination). Do not reorder — append only.
  //
  // Two-state cadence: STATIONARY samples every gps_log_stat_hb_s; a fix is
  // written only if the position has moved gps_log_dist_m from the last
  // logged fix. When reported speed >= gps_log_move_speed_kph the tracker
  // enters MOVING and samples every gps_log_move_hb_s; the same distance
  // filter applies. MOVING returns to STATIONARY after speed has stayed
  // below the threshold for gps_log_stat_hb_s. See GpsTracker.
  uint8_t  gps_log_enabled;        // 0=off, 1=on. Master toggle.
  uint16_t gps_log_dist_m;         // Distance filter, applied in both modes (25 default).
  uint16_t gps_log_stat_hb_s;      // Stationary heartbeat seconds (300 default).
  uint16_t gps_log_move_hb_s;      // Moving heartbeat seconds (15 default).
  uint8_t  gps_log_move_speed_kph; // Speed at/above which we switch to MOVING (5 default).
};