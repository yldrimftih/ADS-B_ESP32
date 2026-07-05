#pragma once
// =====================================================================
//  ADS-B Radar (LVGL) — user configuration
//  Hardware bring-up is handled by ESP32_Display_Panel (board:
//  Waveshare ESP32_S3_TOUCH_LCD_2_1). Only app-level settings here.
// =====================================================================

// ---------------------------- WiFi -----------------------------------
#define WIFI_SSID       "FiberHGW_ZTQH46_2.4GHz"
#define WIFI_PASSWORD   "JedxfhEppd"

// ---------------------------- Radar ----------------------------------
#define MAX_RANGE_NM        50.0f     // outer ring distance (NM)
#define ADSB_FETCH_RADIUS   60        // NM radius asked from API (>= MAX_RANGE_NM, max 250)
#define POLL_INTERVAL_MS    3000UL    // ADS-B refresh (API limit ~1/s, keep >= 1000)
#define REDRAW_INTERVAL_MS  80UL      // ~12 fps sweep (loop no longer blocks on network)
#define MAX_AIRCRAFT        80

#define FALLBACK_LAT        41.0082   // used if IP geolocation fails (Istanbul)
#define FALLBACK_LON        28.9784
