/**
 * ADS-B Radar for Waveshare ESP32-S3-Touch-LCD-2.1
 * -------------------------------------------------------------------
 * Hardware (ST7701 RGB + CST820 touch + TCA9554 expander) is driven by
 * the verified Espressif "ESP32_Display_Panel" board definition. We only
 * build the LVGL UI and the networking on top.
 *
 *  - IP-based location (ip-api.com)
 *  - Live aircraft from airplanes.live (ADSBExchange-compatible JSON)
 *  - Tap an aircraft -> route + airline from adsbdb.com
 *
 * Required libraries (Library Manager):
 *   - ESP32_Display_Panel  (Espressif)   v1.0.5
 *   - lvgl                 (LVGL)        v8.4.0
 *   - ArduinoJson          (B. Blanchon) v7.x
 * arduino-esp32 core: 3.0.0+
 *
 * Tools: ESP32S3 Dev Module | PSRAM: OPI PSRAM | Flash 16MB
 *        Partition: Huge App | USB CDC On Boot: Enabled
 *
 * The board is enabled in esp_panel_board_supported_conf.h
 * (BOARD_WAVESHARE_ESP32_S3_TOUCH_LCD_2_1). Touch orientation, RGB
 * timing and the expander are all handled by that driver.
 */

#include <Arduino.h>
#include <esp_display_panel.hpp>
#include <lvgl.h>
#include "lvgl_v8_port.h"
#include "esp_heap_caps.h"

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "config.h"

using namespace esp_panel::drivers;
using namespace esp_panel::board;

// =====================================================================
//  Geometry (480x480)
// =====================================================================
#define DISP_W 480
#define DISP_H 480
static const int   CX = 240, CY = 240;
static const float R_OUTER   = 224.0f;
static const float PX_PER_NM = R_OUTER / MAX_RANGE_NM;

// =====================================================================
//  State
// =====================================================================
double myLat = FALLBACK_LAT;
double myLon = FALLBACK_LON;
String myCity = "";

struct Aircraft {
  char  hex[8];
  char  flight[10];
  char  type[8];
  char  desc[40];
  char  squawk[6];
  double lat, lon;
  long   alt;
  float  gs;
  float  track;
  long   vs;
  float  sx, sy;
  bool   onScreen;
  bool   valid;
};
Aircraft acList[MAX_AIRCRAFT];
int acCount = 0;

unsigned long lastFetch = 0;
unsigned long lastDraw  = 0;
float sweepAngle = 0.0f;

int  selectedIdx = -1;
int  lastHttp = 0;   // last airplanes.live HTTP code (shown on screen)
int  lastLen  = 0;   // last response length (de-chunked)
WiFiClientSecure g_tls;          // persistent TLS (keep-alive, no per-cycle handshake)
HTTPClient       g_https;
bool             g_began = false;
String routeOrigin, routeDest, airlineName;

volatile bool tapPending   = false;
volatile int  tapX = 0, tapY = 0;
volatile bool popupVisible = false;

// --- threading: network on core 0, UI/render on core 1 ---
SemaphoreHandle_t acMutex;
Aircraft selAc;                 // snapshot of the tapped aircraft
volatile bool routeReq  = false;
volatile bool routeDone = false;
char reqCallsign[10] = {0};

// LVGL objects
static lv_color_t *cbuf = nullptr;
static lv_obj_t *canvas;
static lv_obj_t *popup, *lblTitle, *lblType, *lblRoute, *lblAirline, *lblData;
static lv_obj_t *lblStatus;   // on-screen diagnostics (WiFi/location/aircraft)
static lv_obj_t *sweepLine;            // lightweight rotating sweep (own object)
static lv_point_t sweepPts[2];
static lv_style_t sweepStyle;
volatile bool needRedraw = true;       // redraw radar plot only when data changes

// aircraft as LVGL objects (each repaints only its own small region)
#define MAX_OBJ 36
struct AcObj { lv_obj_t *dot; lv_obj_t *line; lv_obj_t *lbl; lv_point_t pts[2]; };
static AcObj acObj[MAX_OBJ];

// =====================================================================
//  Helpers
// =====================================================================
void trimTrailingSpace(char *s) {
  int n = strlen(s);
  while (n > 0 && s[n - 1] == ' ') s[--n] = 0;
}

String vsText(long vs) {
  if (labs(vs) < 100) return "level";
  return String(vs > 0 ? "+" : "") + String(vs) + " fpm";
}

lv_color_t altColor(long alt) {
  if (alt <= 0)    return lv_color_hex(0x00FF66);
  if (alt < 10000) return lv_color_hex(0x33AAFF);
  if (alt < 25000) return lv_color_hex(0x00E5FF);
  if (alt < 35000) return lv_color_hex(0xFF9500);
  return lv_color_hex(0xFFC400);
}

bool worldToScreen(double lat, double lon, float &sx, float &sy, float &distNM) {
  double dN = (lat - myLat) * 60.0;
  double dE = (lon - myLon) * 60.0 * cos(myLat * M_PI / 180.0);
  distNM = sqrt(dN * dN + dE * dE);
  sx = CX + dE * PX_PER_NM;
  sy = CY - dN * PX_PER_NM;
  return distNM <= MAX_RANGE_NM;
}

// =====================================================================
//  Canvas drawing primitives
// =====================================================================
static void cvLine(int x0, int y0, int x1, int y1, lv_color_t c, int w) {
  lv_point_t pts[2] = {{(lv_coord_t)x0, (lv_coord_t)y0}, {(lv_coord_t)x1, (lv_coord_t)y1}};
  lv_draw_line_dsc_t d; lv_draw_line_dsc_init(&d);
  d.color = c; d.width = w;
  lv_canvas_draw_line(canvas, pts, 2, &d);
}
static void cvDot(int cx, int cy, int r, lv_color_t c) {
  lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d);
  d.bg_color = c; d.bg_opa = LV_OPA_COVER; d.radius = LV_RADIUS_CIRCLE; d.border_width = 0;
  lv_canvas_draw_rect(canvas, cx - r, cy - r, 2 * r, 2 * r, &d);
}
static void cvText(int x, int y, const char *txt, lv_color_t c, const lv_font_t *f) {
  lv_draw_label_dsc_t d; lv_draw_label_dsc_init(&d);
  d.color = c; d.font = f;
  lv_canvas_draw_text(canvas, x, y, 220, &d, txt);
}
static void cvRing(int cx, int cy, int r, lv_color_t c) {
  const int seg = 48;
  int px = cx + r, py = cy;
  for (int i = 1; i <= seg; i++) {
    float a = 2.0f * M_PI * i / seg;
    int nx = cx + (int)(r * cosf(a));
    int ny = cy + (int)(r * sinf(a));
    cvLine(px, py, nx, ny, c, 1);
    px = nx; py = ny;
  }
}

// =====================================================================
//  WiFi + IP geolocation
// =====================================================================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) { delay(300); Serial.print('.'); }
  if (WiFi.status() == WL_CONNECTED) WiFi.setSleep(false);  // no modem power-save -> steady bus, no periodic RGB glitch
  Serial.println(WiFi.status() == WL_CONNECTED ? "\nWiFi OK" : "\nWiFi FAIL");
}

void fetchLocationByIP() {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.begin("http://ip-api.com/json/?fields=status,lat,lon,city");
  if (http.GET() == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getStream()) && doc["status"] == "success") {
      myLat  = doc["lat"].as<double>();
      myLon  = doc["lon"].as<double>();
      myCity = (doc["city"] | "");
      Serial.printf("Location: %s  %.4f, %.4f\n", myCity.c_str(), myLat, myLon);
    }
  }
  http.end();
}

// =====================================================================
//  ADS-B fetch (airplanes.live) — filtered streaming parse
// =====================================================================
void fetchAircraft() {
  if (WiFi.status() != WL_CONNECTED) return;
  String url = "https://api.airplanes.live/v2/point/" +
               String(myLat, 5) + "/" + String(myLon, 5) + "/" + String(ADSB_FETCH_RADIUS);
  if (!g_began) {
    g_tls.setInsecure();
    g_https.setReuse(true);
    if (!g_https.begin(g_tls, url)) { lastHttp = -100; return; }
    g_https.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    g_https.addHeader("User-Agent", "ESP32-ADSB-Radar/1.0");
    g_began = true;
  }
  int code = g_https.GET();
  lastHttp = code;
  if (code <= 0) { g_https.end(); g_began = false; return; }  // dropped -> rebuild next cycle
  if (code == 200) {
    String payload = g_https.getString();  // de-chunks the response
    lastLen = payload.length();
    JsonDocument filter;
    JsonObject f = filter["ac"].add<JsonObject>();
    f["hex"] = true; f["flight"] = true; f["t"] = true; f["desc"] = true;
    f["alt_baro"] = true; f["gs"] = true; f["track"] = true;
    f["baro_rate"] = true; f["squawk"] = true; f["lat"] = true; f["lon"] = true;
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, payload,
                                               DeserializationOption::Filter(filter));
    if (!err) {
      xSemaphoreTake(acMutex, portMAX_DELAY);
      acCount = 0;
      for (JsonObject ac : doc["ac"].as<JsonArray>()) {
        if (acCount >= MAX_AIRCRAFT) break;
        if (ac["lat"].isNull() || ac["lon"].isNull()) continue;
        Aircraft &a = acList[acCount];
        a.lat = ac["lat"].as<double>();
        a.lon = ac["lon"].as<double>();
        a.alt = ac["alt_baro"].is<long>() ? ac["alt_baro"].as<long>() : 0;
        a.gs    = ac["gs"]    | 0.0f;
        a.track = ac["track"] | 0.0f;
        a.vs    = ac["baro_rate"] | 0L;
        strlcpy(a.flight, (ac["flight"] | ""), sizeof(a.flight));
        trimTrailingSpace(a.flight);
        strlcpy(a.type,   (ac["t"] | ""), sizeof(a.type));
        strlcpy(a.desc,   (ac["desc"] | ""), sizeof(a.desc));
        strlcpy(a.squawk, (ac["squawk"] | ""), sizeof(a.squawk));
        strlcpy(a.hex,    (ac["hex"] | ""), sizeof(a.hex));
        a.onScreen = false; a.valid = true; acCount++;
      }
      xSemaphoreGive(acMutex);
      Serial.printf("Aircraft received: %d\n", acCount);
    } else {
      Serial.printf("JSON err: %s\n", err.c_str());
    }
  } else {
    Serial.printf("HTTP %d\n", code);
  }
  // keep TLS alive (no end) -> no handshake next cycle
}

// =====================================================================
//  Route + airline lookup (adsbdb) — only on tap
// =====================================================================
void lookupRoute(const char *callsign) {
  routeOrigin = ""; routeDest = ""; airlineName = "";
  if (strlen(callsign) == 0 || WiFi.status() != WL_CONNECTED) return;
  WiFiClientSecure client; client.setInsecure();
  HTTPClient https;
  String url = "https://api.adsbdb.com/v0/callsign/" + String(callsign);
  if (!https.begin(client, url)) return;
  if (https.GET() == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, https.getStream())) {
      JsonVariant fr = doc["response"]["flightroute"];
      if (!fr.isNull()) {
        airlineName = (fr["airline"]["name"] | "");
        routeOrigin = (fr["origin"]["iata_code"] | "");
        routeDest   = (fr["destination"]["iata_code"] | "");
      }
    }
  }
  https.end();
}

// =====================================================================
//  Radar rendering (canvas) — call under LVGL lock
// =====================================================================
void drawBackground() {            // static radar face — drawn once
  if (!lvgl_port_lock(-1)) return;
  lv_canvas_fill_bg(canvas, lv_color_black(), LV_OPA_COVER);
  lv_color_t ring = lv_color_hex(0x004D1A);
  lv_color_t axis = lv_color_hex(0x003311);
  cvRing(CX, CY, (int)R_OUTER, ring);
  cvRing(CX, CY, (int)(R_OUTER * 0.66f), ring);
  cvRing(CX, CY, (int)(R_OUTER * 0.33f), ring);
  cvLine(CX - (int)R_OUTER, CY, CX + (int)R_OUTER, CY, axis, 1);
  cvLine(CX, CY - (int)R_OUTER, CX, CY + (int)R_OUTER, axis, 1);
  lv_color_t lab = lv_color_hex(0x33DDFF);
  cvText(CX - 8, 4,   "N", lab, &lv_font_montserrat_20);
  cvText(CX - 8, 452, "S", lab, &lv_font_montserrat_20);
  cvText(452, CY - 14, "E", lab, &lv_font_montserrat_20);
  cvText(6,   CY - 14, "W", lab, &lv_font_montserrat_20);
  char rb[12];
  snprintf(rb, sizeof(rb), "%d NM", (int)(MAX_RANGE_NM * 0.66f));
  cvText(CX + (int)(R_OUTER * 0.66f) - 64, CY + 4, rb, lab, &lv_font_montserrat_16);
  snprintf(rb, sizeof(rb), "%d NM", (int)MAX_RANGE_NM);
  cvText(CX + (int)R_OUTER - 74, CY + 4, rb, lab, &lv_font_montserrat_16);
  cvDot(CX, CY, 5, lv_color_hex(0x00FF66));     // own position
  lv_obj_invalidate(canvas);
  lvgl_port_unlock();
}

void updateAircraft() {            // position the object pool — tiny dirty regions
  lvgl_port_lock(-1);
  xSemaphoreTake(acMutex, portMAX_DELAY);
  int slot = 0;
  for (int i = 0; i < acCount; i++) {
    Aircraft &a = acList[i];
    a.onScreen = false;
    if (!a.valid) continue;
    float x, y, d;
    if (!worldToScreen(a.lat, a.lon, x, y, d)) continue;
    if (slot >= MAX_OBJ) continue;
    a.sx = x; a.sy = y; a.onScreen = true;
    AcObj &o = acObj[slot];
    lv_color_t c = altColor(a.alt);
    float tr = a.track * M_PI / 180.0f;
    o.pts[0] = (lv_point_t){(lv_coord_t)x, (lv_coord_t)y};
    o.pts[1] = (lv_point_t){(lv_coord_t)(x + 22 * sinf(tr)), (lv_coord_t)(y - 22 * cosf(tr))};
    lv_obj_set_style_line_color(o.line, c, 0);
    lv_line_set_points(o.line, o.pts, 2);
    lv_obj_clear_flag(o.line, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_bg_color(o.dot, c, 0);
    lv_obj_set_pos(o.dot, (int)x - 5, (int)y - 5);
    lv_obj_clear_flag(o.dot, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(o.lbl, strlen(a.type) ? a.type : a.flight);
    lv_obj_set_style_text_color(o.lbl, c, 0);
    lv_obj_set_pos(o.lbl, (int)x + 8, (int)y - 8);
    lv_obj_clear_flag(o.lbl, LV_OBJ_FLAG_HIDDEN);
    slot++;
  }
  for (int sx = slot; sx < MAX_OBJ; sx++) {
    lv_obj_add_flag(acObj[sx].dot,  LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(acObj[sx].line, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(acObj[sx].lbl,  LV_OBJ_FLAG_HIDDEN);
  }
  xSemaphoreGive(acMutex);
  lvgl_port_unlock();
}

// =====================================================================
//  Popup
// =====================================================================
static void close_cb(lv_event_t *e) {
  lv_obj_add_flag(popup, LV_OBJ_FLAG_HIDDEN);
  popupVisible = false;
}

static void canvas_touch_cb(lv_event_t *e) {
  lv_indev_t *indev = lv_indev_get_act();
  if (!indev) return;
  lv_point_t p; lv_indev_get_point(indev, &p);
  tapX = p.x; tapY = p.y; tapPending = true;   // handled in loop()
}

void showPopupFor() {
  Aircraft &a = selAc;
  float sx, sy, d; worldToScreen(a.lat, a.lon, sx, sy, d);

  lvgl_port_lock(-1);
  lv_label_set_text(lblTitle, strlen(a.flight) ? a.flight : a.hex);
  lv_label_set_text(lblType,  strlen(a.desc) ? a.desc : a.type);
  if (routeOrigin.length() && routeDest.length()) {
    char r[24]; snprintf(r, sizeof(r), "%s -> %s", routeOrigin.c_str(), routeDest.c_str());
    lv_label_set_text(lblRoute, r);
    lv_obj_clear_flag(lblRoute, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_add_flag(lblRoute, LV_OBJ_FLAG_HIDDEN);
  }
  if (airlineName.length()) {
    lv_label_set_text(lblAirline, airlineName.c_str());
    lv_obj_clear_flag(lblAirline, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_add_flag(lblAirline, LV_OBJ_FLAG_HIDDEN);
  }
  char buf[170];
  snprintf(buf, sizeof(buf),
           "Alt: %ld ft   V/S: %s\nSpd: %d kt   Trk: %d deg\nDist: %.1f NM   Sq: %s",
           a.alt, vsText(a.vs).c_str(), (int)a.gs, (int)a.track, d, a.squawk);
  lv_label_set_text(lblData, buf);

  lv_obj_clear_flag(popup, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(popup);
  popupVisible = true;
  lvgl_port_unlock();
}

void setStatus(const String &msg) {
  if (!lblStatus) return;
  lvgl_port_lock(-1);
  lv_label_set_text(lblStatus, msg.c_str());
  lv_obj_move_foreground(lblStatus);
  lvgl_port_unlock();
}

void buildUI() {
  lvgl_port_lock(-1);

  cbuf = (lv_color_t *)heap_caps_malloc(LV_CANVAS_BUF_SIZE_TRUE_COLOR(DISP_W, DISP_H),
                                        MALLOC_CAP_SPIRAM);
  if (!cbuf) {
    Serial.println("Canvas buffer alloc failed (PSRAM?)");
  }
  lv_obj_set_style_bg_color(lv_scr_act(), lv_color_black(), 0);

  canvas = lv_canvas_create(lv_scr_act());
  lv_canvas_set_buffer(canvas, cbuf, DISP_W, DISP_H, LV_IMG_CF_TRUE_COLOR);
  lv_obj_center(canvas);
  lv_obj_add_flag(canvas, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(canvas, canvas_touch_cb, LV_EVENT_PRESSED, NULL);
  lv_canvas_fill_bg(canvas, lv_color_black(), LV_OPA_COVER);

  // rotating sweep as its own light object (only its region repaints)
  lv_style_init(&sweepStyle);
  lv_style_set_line_color(&sweepStyle, lv_color_hex(0x00FF66));
  lv_style_set_line_width(&sweepStyle, 2);
  sweepLine = lv_line_create(lv_scr_act());
  lv_obj_add_style(sweepLine, &sweepStyle, 0);
  sweepPts[0].x = CX; sweepPts[0].y = CY;
  sweepPts[1].x = CX; sweepPts[1].y = CY - (int)R_OUTER;
  lv_line_set_points(sweepLine, sweepPts, 2);

  // aircraft object pool — hidden until used
  for (int i = 0; i < MAX_OBJ; i++) {
    AcObj &o = acObj[i];
    o.line = lv_line_create(lv_scr_act());
    lv_obj_set_style_line_width(o.line, 2, 0);
    lv_obj_add_flag(o.line, LV_OBJ_FLAG_HIDDEN);
    o.dot = lv_obj_create(lv_scr_act());
    lv_obj_remove_style_all(o.dot);
    lv_obj_set_size(o.dot, 10, 10);
    lv_obj_set_style_radius(o.dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(o.dot, LV_OPA_COVER, 0);
    lv_obj_clear_flag(o.dot, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(o.dot, LV_OBJ_FLAG_HIDDEN);
    o.lbl = lv_label_create(lv_scr_act());
    lv_obj_set_style_text_font(o.lbl, &lv_font_montserrat_16, 0);
    lv_obj_add_flag(o.lbl, LV_OBJ_FLAG_HIDDEN);
  }

  // popup
  popup = lv_obj_create(lv_scr_act());
  lv_obj_set_size(popup, 300, 270);
  lv_obj_center(popup);
  lv_obj_set_style_bg_color(popup, lv_color_hex(0x0A1830), 0);
  lv_obj_set_style_border_color(popup, lv_color_hex(0x00BBFF), 0);
  lv_obj_set_style_border_width(popup, 2, 0);
  lv_obj_set_style_radius(popup, 16, 0);
  lv_obj_set_flex_flow(popup, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(popup, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

  lblTitle = lv_label_create(popup);
  lv_obj_set_style_text_font(lblTitle, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(lblTitle, lv_color_white(), 0);

  lblType = lv_label_create(popup);
  lv_obj_set_style_text_font(lblType, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblType, lv_color_hex(0x33DDFF), 0);

  lblRoute = lv_label_create(popup);
  lv_obj_set_style_text_font(lblRoute, &lv_font_montserrat_24, 0);
  lv_obj_set_style_text_color(lblRoute, lv_color_white(), 0);

  lblAirline = lv_label_create(popup);
  lv_obj_set_style_text_font(lblAirline, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblAirline, lv_color_hex(0x33DDFF), 0);

  lblData = lv_label_create(popup);
  lv_obj_set_style_text_font(lblData, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblData, lv_color_white(), 0);
  lv_obj_set_style_text_align(lblData, LV_TEXT_ALIGN_CENTER, 0);

  lv_obj_t *btn = lv_btn_create(popup);
  lv_obj_set_style_bg_color(btn, lv_color_hex(0x1565C0), 0);
  lv_obj_t *bl = lv_label_create(btn);
  lv_label_set_text(bl, "Close");
  lv_obj_set_style_text_font(bl, &lv_font_montserrat_20, 0);
  lv_obj_center(bl);
  lv_obj_add_event_cb(btn, close_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_add_flag(popup, LV_OBJ_FLAG_HIDDEN);

  // bottom status line (always on top)
  lblStatus = lv_label_create(lv_scr_act());
  lv_obj_set_style_text_font(lblStatus, &lv_font_montserrat_16, 0);
  lv_obj_set_style_text_color(lblStatus, lv_color_hex(0xFFD000), 0);
  lv_obj_set_style_bg_color(lblStatus, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(lblStatus, LV_OPA_60, 0);
  lv_obj_set_style_pad_all(lblStatus, 4, 0);
  lv_label_set_text(lblStatus, "Basliyor...");
  lv_obj_align(lblStatus, LV_ALIGN_BOTTOM_MID, 0, -34);

  lvgl_port_unlock();
}

// =====================================================================
//  Network task (core 0) — keeps all blocking WiFi/HTTPS off the UI core
// =====================================================================
void netTask(void *pv) {
  fetchLocationByIP();
  unsigned long lastF = 0;
  for (;;) {
    if (routeReq) {
      lookupRoute(reqCallsign);
      routeReq  = false;
      routeDone = true;
    }
    unsigned long now = millis();
    if (now - lastF >= POLL_INTERVAL_MS) {
      lastF = now;
      fetchAircraft();
      needRedraw = true;
      char b[110];
      if (WiFi.status() != WL_CONNECTED)
        snprintf(b, sizeof(b), "WiFi YOK - 2.4GHz ag/sifre kontrol");
      else
        // snprintf(b, sizeof(b), "%s %.1f,%.1f Uc:%d H:%d L:%d", myCity.length() ? myCity.c_str() : "?", myLat, myLon, acCount, lastHttp, lastLen);
        snprintf(b, sizeof(b), "%s %.1f,%.1f Uc:%d H:%d", myCity.length() ? myCity.c_str() : "?", myLat, myLon, acCount, lastHttp);
      setStatus(b);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println("Initializing board");
  Board *board = new Board();
  board->init();
#if LVGL_PORT_AVOID_TEARING_MODE
  auto lcd = board->getLCD();
  lcd->configFrameBufferNumber(LVGL_PORT_DISP_BUFFER_NUM);
#if ESP_PANEL_DRIVERS_BUS_ENABLE_RGB && CONFIG_IDF_TARGET_ESP32S3
  auto lcd_bus = lcd->getBus();
  if (lcd_bus->getBasicAttributes().type == ESP_PANEL_BUS_TYPE_RGB) {
    static_cast<BusRGB *>(lcd_bus)->configRGB_BounceBufferSize(lcd->getFrameWidth() * 10);
    static_cast<BusRGB *>(lcd_bus)->configRGB_FreqHz(12 * 1000 * 1000);  // 16->12 MHz: less PSRAM bandwidth -> fewer scan glitches
  }
#endif
#endif
  assert(board->begin());

  Serial.println("Initializing LVGL");
  lvgl_port_init(board->getLCD(), board->getTouch());

  Serial.println("Building UI");
  buildUI();
  drawBackground();          // static radar face, drawn once

  setStatus("WiFi baglaniyor...");
  connectWiFi();
  setStatus(WiFi.status() == WL_CONNECTED ? "WiFi OK - konum..." : "WiFi FAIL - SSID/sifre/2.4GHz?");

  acMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(netTask, "net", 8192, NULL, 1, NULL, 0);  // network on core 0

  lastDraw = 0;
}

void loop() {
  unsigned long now = millis();

  // tap: pick nearest aircraft, hand the (blocking) route lookup to the net task
  if (tapPending) {
    tapPending = false;
    if (!popupVisible && !routeReq && !routeDone) {
      int best = -1; long bestD = 28 * 28;
      xSemaphoreTake(acMutex, portMAX_DELAY);
      for (int i = 0; i < acCount; i++) {
        if (!acList[i].onScreen) continue;
        long dx = tapX - (long)acList[i].sx;
        long dy = tapY - (long)acList[i].sy;
        long dd = dx * dx + dy * dy;
        if (dd <= bestD) { bestD = dd; best = i; }
      }
      if (best >= 0) selAc = acList[best];   // stable snapshot
      xSemaphoreGive(acMutex);
      if (best >= 0) {
        strlcpy(reqCallsign, selAc.flight, sizeof(reqCallsign));
        routeReq = true;                     // net task performs the HTTPS lookup
      }
    }
  }

  // route lookup finished -> open popup on the UI thread
  if (routeDone) {
    routeDone = false;
    showPopupFor();
  }

  // animate sweep — only the thin line region repaints (low PSRAM traffic)
  if (now - lastDraw >= REDRAW_INTERVAL_MS) {
    lastDraw = now;
    sweepAngle += 0.12f;  // ~4 s per revolution
    if (sweepAngle > TWO_PI) sweepAngle -= TWO_PI;
    lvgl_port_lock(-1);
    sweepPts[1].x = CX + (int)(R_OUTER * sinf(sweepAngle));
    sweepPts[1].y = CY - (int)(R_OUTER * cosf(sweepAngle));
    lv_line_set_points(sweepLine, sweepPts, 2);
    lvgl_port_unlock();
  }

  // redraw the radar plot (rings + aircraft) only when new data arrived
  if (needRedraw) {
    needRedraw = false;
    updateAircraft();
  }

  delay(5);   // let the LVGL task and WiFi run
}
