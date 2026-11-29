/*
 * ===========================================================================
 *  ES3N28P Firmware  -  LCDWIKI 2.8" ESP32-S3 display (ILI9341V, 240x320)
 *  Touch is NOT used. The whole UI runs on two buttons.
 * ===========================================================================
 *
 *  BUTTONS (active LOW, internal pull-ups - wire each button GPIO <-> GND)
 *    A = GPIO14  (expansion header "IO2 IO14 IO21")
 *    B = GPIO21  (expansion header)
 *    The on-board BOOT key (GPIO0) also works as button A, so you can try the
 *    firmware before wiring anything. (RESET is wired to the chip's EN pin and
 *    cannot be read as a button.)
 *
 *  CONTROLS
 *    Menu ........ A = next item, hold A = previous item, B = open
 *    Any app ..... hold B (0.6 s)  or  hold A+B together (0.8 s) = back to menu
 *    Snake ....... A = turn left, B = turn right (tap)
 *    Stopwatch ... A = start/stop, B = lap (running) / reset (stopped)
 *    Wi-Fi ....... A = scroll, B = rescan
 *    RGB LED ..... A = previous mode, B = next mode
 *    Brightness .. A = dimmer, B = brighter
 *
 *  ARDUINO IDE SETTINGS
 *    Board: "ESP32S3 Dev Module"   Flash Size: 16MB   PSRAM: "OPI PSRAM"
 *    USB CDC On Boot: "Enabled"     Partition: any 16MB scheme
 *    Library: LovyanGFX (Library Manager)
 *
 *  Works with ESP32 Arduino core 2.x and 3.x.
 * ===========================================================================
 */

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <esp_mac.h>
#include <LovyanGFX.hpp>
#include <WiFi.h>
#include <Preferences.h>

// ---------------------------------------------------------------- pins ----
static constexpr int PIN_LCD_SCLK = 12;
static constexpr int PIN_LCD_MOSI = 11;
static constexpr int PIN_LCD_MISO = 13;
static constexpr int PIN_LCD_CS   = 10;
static constexpr int PIN_LCD_DC   = 46;
static constexpr int PIN_LCD_BL   = 45;   // HIGH = backlight on
static constexpr int PIN_RGB_LED  = 42;   // WS2812-type single LED
static constexpr int PIN_BAT_ADC  = 9;
static constexpr int PIN_AMP_EN   = 1;    // speaker amp, LOW = enabled

static constexpr int PIN_BTN_A    = 14;
static constexpr int PIN_BTN_B    = 21;
static constexpr int PIN_BTN_BOOT = 0;

// Battery divider ratio. 2.0 assumes two equal resistors - check the
// schematic and adjust if the voltage shown is off.
static constexpr float BAT_DIVIDER = 2.0f;

// --------------------------------------------------------------- tuning ---
static constexpr uint32_t DEBOUNCE_MS = 25;
static constexpr uint32_t LONG_MS     = 600;
static constexpr uint32_t CHORD_MS    = 800;
static constexpr uint32_t FRAME_MS    = 33;     // ~30 fps cap

static constexpr int W = 240, H = 320;
static constexpr int HEADER_H = 28, FOOTER_H = 24;

// --------------------------------------------------------------- colors ---
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static constexpr uint16_t C_BG     = rgb(10, 12, 20);
static constexpr uint16_t C_PANEL  = rgb(28, 32, 48);
static constexpr uint16_t C_FIELD  = rgb(16, 20, 32);
static constexpr uint16_t C_TEXT   = rgb(235, 238, 245);
static constexpr uint16_t C_DIM    = rgb(130, 138, 160);
static constexpr uint16_t C_ACCENT = rgb(64, 156, 255);
static constexpr uint16_t C_GREEN  = rgb(60, 210, 120);
static constexpr uint16_t C_DKGRN  = rgb(30, 140, 80);
static constexpr uint16_t C_RED    = rgb(240, 80, 80);
static constexpr uint16_t C_YELLOW = rgb(250, 200, 60);
static constexpr uint16_t C_ORANGE = rgb(255, 140, 50);
static constexpr uint16_t C_PURPLE = rgb(170, 110, 255);
static constexpr uint16_t C_CYAN   = rgb(60, 220, 230);
static constexpr uint16_t C_BLACK  = rgb(0, 0, 0);

// -------------------------------------------------------------- display ---
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI       _bus;
 public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host   = SPI2_HOST;
      cfg.spi_mode   = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = false;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = PIN_LCD_SCLK;
      cfg.pin_mosi = PIN_LCD_MOSI;
      cfg.pin_miso = PIN_LCD_MISO;
      cfg.pin_dc   = PIN_LCD_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs   = PIN_LCD_CS;
      cfg.pin_rst  = -1;          // LCD reset is tied to the ESP32 EN pin
      cfg.pin_busy = -1;
      cfg.panel_width  = 240;
      cfg.panel_height = 320;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.readable  = true;
      cfg.invert    = true;       // IPS panel. If colors look negative, set false
      cfg.rgb_order = false;      // If red/blue are swapped, set true
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};

LGFX tft;
LGFX_Sprite canvas(&tft);
Preferences prefs;
bool dirty = true;          // screen needs redraw

// ------------------------------------------------------------ backlight ---
uint8_t brightness = 80;    // percent

void blInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_LCD_BL, 5000, 8);
#else
  ledcSetup(0, 5000, 8);
  ledcAttachPin(PIN_LCD_BL, 0);
#endif
}

void blSet(uint8_t pct) {
  uint32_t duty = (uint32_t)pct * 255 / 100;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_LCD_BL, duty);
#else
  ledcWrite(0, duty);
#endif
}

// -------------------------------------------------------------- RGB LED ---
enum { LED_OFF, LED_RED, LED_GREEN, LED_BLUE, LED_WHITE, LED_RAINBOW, LED_BREATHE, LED_MODES };
const char* LED_NAMES[LED_MODES] = {"Off", "Red", "Green", "Blue", "White", "Rainbow", "Breathe"};
static constexpr uint8_t LED_LEVEL = 40;   // keep it gentle, WS2812s are bright

uint8_t ledMode = LED_OFF;
uint8_t ledR = 255, ledG = 255, ledB = 255;   // last written (sentinel forces 1st write)
uint8_t flR, flG, flB;
uint32_t ledFlashUntil = 0;

void hsv(uint16_t h, uint8_t v, uint8_t& r, uint8_t& g, uint8_t& b) {
  h %= 360;
  uint8_t region = h / 60;
  uint8_t rem = (uint8_t)((h % 60) * v / 60);
  switch (region) {
    case 0:  r = v;       g = rem;     b = 0;       break;
    case 1:  r = v - rem; g = v;       b = 0;       break;
    case 2:  r = 0;       g = v;       b = rem;     break;
    case 3:  r = 0;       g = v - rem; b = v;       break;
    case 4:  r = rem;     g = 0;       b = v;       break;
    default: r = v;       g = 0;       b = v - rem; break;
  }
}

void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
  if (r == ledR && g == ledG && b == ledB) return;
  ledR = r; ledG = g; ledB = b;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PIN_RGB_LED, r, g, b);
#else
  neopixelWrite(PIN_RGB_LED, r, g, b);
#endif
}

void ledFlash(uint8_t r, uint8_t g, uint8_t b, uint32_t ms) {
  flR = r; flG = g; flB = b;
  ledFlashUntil = millis() + ms;
}

void ledService(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 20) return;
  last = now;
  uint8_t r = 0, g = 0, b = 0;
  if ((int32_t)(ledFlashUntil - now) > 0) {
    r = flR; g = flG; b = flB;
  } else {
    switch (ledMode) {
      case LED_RED:     r = LED_LEVEL; break;
      case LED_GREEN:   g = LED_LEVEL; break;
      case LED_BLUE:    b = LED_LEVEL; break;
      case LED_WHITE:   r = g = b = LED_LEVEL; break;
      case LED_RAINBOW: hsv((now / 10) % 360, LED_LEVEL, r, g, b); break;
      case LED_BREATHE: {
        float t = (sinf(now / 600.0f) + 1.0f) * 0.5f;
        g = b = (uint8_t)(t * LED_LEVEL);
      } break;
      default: break;
    }
  }
  ledWrite(r, g, b);
}

// -------------------------------------------------------------- battery ---
float batV = 0;

void batUpdate(uint32_t now, bool force = false) {
  static uint32_t last = 0;
  if (!force && now - last < 2000) return;
  last = now;
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
  batV = sum / 8.0f / 1000.0f * BAT_DIVIDER;
}

int batPct() {                       // -1 = no battery detected
  if (batV < 2.5f) return -1;
  int p = (int)((batV - 3.3f) / (4.2f - 3.3f) * 100.0f);
  return constrain(p, 0, 100);
}

// -------------------------------------------------------------- buttons ---
enum : uint8_t { EV_PRESS = 1, EV_SHORT = 2, EV_LONG = 4 };

struct Btn {
  uint8_t pin, pin2;               // pin2 = 0xFF if unused
  bool raw, down, longSent, suppress;
  uint32_t tChange, tDown;
  uint8_t ev;
};

Btn btnA = {PIN_BTN_A, PIN_BTN_BOOT, false, false, false, false, 0, 0, 0};
Btn btnB = {PIN_BTN_B, 0xFF,         false, false, false, false, 0, 0, 0};
bool chordFired = false;

void btnUpdate(Btn& b, uint32_t now) {
  b.ev = 0;
  bool r = digitalRead(b.pin) == LOW || (b.pin2 != 0xFF && digitalRead(b.pin2) == LOW);
  if (r != b.raw) { b.raw = r; b.tChange = now; }
  if (now - b.tChange >= DEBOUNCE_MS && r != b.down) {
    b.down = r;
    if (r) {
      b.tDown = now;
      b.longSent = false;
      if (!b.suppress) b.ev |= EV_PRESS;
    } else {
      if (!b.longSent && !b.suppress) b.ev |= EV_SHORT;
      b.suppress = false;
    }
  }
  if (b.down && !b.longSent && !b.suppress && now - b.tDown >= LONG_MS) {
    b.longSent = true;
    b.ev |= EV_LONG;
  }
}

// ----------------------------------------------------------- UI helpers ---
void drawHeader(const char* title, uint16_t accent) {
  canvas.fillRect(0, 0, W, HEADER_H, C_PANEL);
  canvas.fillRect(0, HEADER_H - 2, W, 2, accent);
  canvas.setFont(&fonts::FreeSansBold9pt7b);
  canvas.setTextColor(C_TEXT);
  canvas.setTextDatum(textdatum_t::middle_left);
  canvas.drawString(title, 8, HEADER_H / 2);

  // battery icon
  int x = W - 34, y = 8;
  int p = batPct();
  canvas.drawRect(x, y, 24, 12, C_TEXT);
  canvas.fillRect(x + 24, y + 3, 2, 6, C_TEXT);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(textdatum_t::middle_right);
  if (p < 0) {
    canvas.setTextColor(C_DIM);
    canvas.drawString("USB", x - 4, HEADER_H / 2);
  } else {
    uint16_t c = p > 50 ? C_GREEN : (p > 20 ? C_YELLOW : C_RED);
    canvas.fillRect(x + 2, y + 2, 20 * p / 100, 8, c);
    char buf[8];
    snprintf(buf, sizeof(buf), "%d%%", p);
    canvas.setTextColor(C_DIM);
    canvas.drawString(buf, x - 4, HEADER_H / 2);
  }
}

void drawFooter(const char* left, const char* right) {
  int y = H - FOOTER_H;
  canvas.fillRect(0, y, W, FOOTER_H, C_PANEL);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(C_DIM);
  canvas.setTextDatum(textdatum_t::middle_left);
  canvas.drawString(left, 8, y + FOOTER_H / 2);
  canvas.setTextDatum(textdatum_t::middle_right);
  canvas.drawString(right, W - 8, y + FOOTER_H / 2);
}

void fmtUptime(char* buf, size_t n, uint32_t ms) {
  uint32_t s = ms / 1000;
  snprintf(buf, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600),
           (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
}

// ======================================================================
//  APP: System info
// ======================================================================
namespace info {
void enter() {}
void leave() {}

void update(uint8_t a, uint8_t b, uint32_t now) {
  if (a & EV_SHORT) { batUpdate(now, true); dirty = true; }
}

void row(int y, const char* k, const char* v) {
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(textdatum_t::middle_left);
  canvas.setTextColor(C_DIM);
  canvas.drawString(k, 12, y);
  canvas.setTextDatum(textdatum_t::middle_right);
  canvas.setTextColor(C_TEXT);
  canvas.drawString(v, W - 12, y);
  canvas.drawFastHLine(12, y + 12, W - 24, C_PANEL);
}

void draw(uint32_t now) {
  char v[40];
  int y = HEADER_H + 20, dy = 28;

  snprintf(v, sizeof(v), "%s rev %d", ESP.getChipModel(), ESP.getChipRevision());
  row(y, "Chip", v); y += dy;
  snprintf(v, sizeof(v), "%d cores @ %lu MHz", ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  row(y, "CPU", v); y += dy;
  snprintf(v, sizeof(v), "%lu MB", (unsigned long)(ESP.getFlashChipSize() / (1024 * 1024)));
  row(y, "Flash", v); y += dy;
  if (ESP.getPsramSize() > 0)
    snprintf(v, sizeof(v), "%lu KB free / %lu MB", (unsigned long)(ESP.getFreePsram() / 1024),
             (unsigned long)(ESP.getPsramSize() / (1024 * 1024)));
  else
    snprintf(v, sizeof(v), "not enabled");
  row(y, "PSRAM", v); y += dy;
  snprintf(v, sizeof(v), "%lu KB", (unsigned long)(ESP.getFreeHeap() / 1024));
  row(y, "Free heap", v); y += dy;

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(v, sizeof(v), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  row(y, "MAC", v); y += dy;

  fmtUptime(v, sizeof(v), now);
  row(y, "Uptime", v); y += dy;

  int p = batPct();
  if (p < 0) snprintf(v, sizeof(v), "none (%.2f V)", batV);
  else       snprintf(v, sizeof(v), "%.2f V  (%d%%)", batV, p);
  row(y, "Battery", v); y += dy;

  drawFooter("A: refresh", "hold B: back");
}
}  // namespace info

// ======================================================================
//  APP: Snake (two-button, relative turning)
// ======================================================================
namespace snake {
constexpr int CELL = 12, COLS = 20, ROWS = 22;
constexpr int OY = HEADER_H + 4;                 // 32 .. 296
struct P { int8_t x, y; };

P body[COLS * ROWS];
int len, dir;                                    // 0 up, 1 right, 2 down, 3 left
P food;
bool over;
uint32_t lastStep, overAt;
uint16_t stepMs;
int score, best;
int8_t turns[3];
int nTurns;

bool occupied(int x, int y) {
  for (int i = 0; i < len; i++)
    if (body[i].x == x && body[i].y == y) return true;
  return false;
}

void placeFood() {
  do {
    food.x = random(COLS);
    food.y = random(ROWS);
  } while (occupied(food.x, food.y));
}

void reset() {
  len = 4; dir = 1;
  for (int i = 0; i < len; i++) { body[i].x = COLS / 2 - i; body[i].y = ROWS / 2; }
  score = 0; stepMs = 180; over = false; nTurns = 0;
  placeFood();
  lastStep = millis();
  dirty = true;
}

void gameOver(uint32_t now) {
  over = true; overAt = now;
  if (score > best) { best = score; prefs.putInt("best", best); }
  ledFlash(LED_LEVEL, 0, 0, 400);
  dirty = true;
}

void enter() { best = prefs.getInt("best", 0); reset(); }
void leave() {}

void update(uint8_t a, uint8_t b, uint32_t now) {
  if (over) {
    if (((a | b) & EV_PRESS) && now - overAt > 600) reset();
    return;
  }
  if ((a & EV_PRESS) && nTurns < 3) turns[nTurns++] = -1;
  if ((b & EV_PRESS) && nTurns < 3) turns[nTurns++] = +1;

  if (now - lastStep < stepMs) return;
  lastStep = now;

  if (nTurns) {
    dir = (dir + turns[0] + 4) % 4;
    memmove(turns, turns + 1, --nTurns);
  }
  static const int8_t dx[4] = {0, 1, 0, -1}, dy[4] = {-1, 0, 1, 0};
  P h = {(int8_t)(body[0].x + dx[dir]), (int8_t)(body[0].y + dy[dir])};

  if (h.x < 0 || h.x >= COLS || h.y < 0 || h.y >= ROWS) { gameOver(now); return; }
  bool grow = (h.x == food.x && h.y == food.y);
  int check = grow ? len : len - 1;              // tail moves away unless growing
  for (int i = 0; i < check; i++)
    if (body[i].x == h.x && body[i].y == h.y) { gameOver(now); return; }

  if (grow && len < COLS * ROWS) len++;
  memmove(&body[1], &body[0], (len - 1) * sizeof(P));
  body[0] = h;

  if (grow) {
    score++;
    if (stepMs > 70) stepMs -= 5;
    ledFlash(0, LED_LEVEL, 0, 120);
    if (len < COLS * ROWS) placeFood();
  }
  dirty = true;
}

void draw(uint32_t) {
  char t[24];
  snprintf(t, sizeof(t), "Snake   %d", score);
  drawHeader(t, C_GREEN);

  canvas.fillRect(0, OY, W, ROWS * CELL, C_FIELD);
  canvas.fillCircle(food.x * CELL + CELL / 2, OY + food.y * CELL + CELL / 2, CELL / 2 - 1, C_RED);
  for (int i = len - 1; i >= 0; i--) {
    uint16_t c = (i == 0) ? C_GREEN : C_DKGRN;
    canvas.fillRoundRect(body[i].x * CELL + 1, OY + body[i].y * CELL + 1, CELL - 2, CELL - 2, 3, c);
  }

  if (over) {
    canvas.fillRoundRect(30, 120, 180, 90, 8, C_PANEL);
    canvas.drawRoundRect(30, 120, 180, 90, 8, C_RED);
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextColor(C_RED);
    canvas.drawString("GAME OVER", W / 2, 145);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(C_TEXT);
    snprintf(t, sizeof(t), "Score %d   Best %d", score, best);
    canvas.drawString(t, W / 2, 172);
    canvas.setTextColor(C_DIM);
    canvas.drawString("press A or B to retry", W / 2, 192);
  }

  snprintf(t, sizeof(t), "Best %d", best);
  drawFooter("A: left   B: right", t);
}
}  // namespace snake

// ======================================================================
//  APP: Stopwatch
// ======================================================================
namespace stopwatch {
bool running = false;
uint32_t startMs = 0, accum = 0;
uint32_t laps[4];
int nLaps = 0;

uint32_t elapsed(uint32_t now) { return accum + (running ? now - startMs : 0); }

void fmt(char* buf, size_t n, uint32_t ms) {
  snprintf(buf, n, "%02lu:%02lu.%02lu", (unsigned long)(ms / 60000),
           (unsigned long)((ms / 1000) % 60), (unsigned long)((ms / 10) % 100));
}

void enter() { dirty = true; }
void leave() {}

void update(uint8_t a, uint8_t b, uint32_t now) {
  if (a & EV_SHORT) {
    if (running) { accum += now - startMs; running = false; ledFlash(LED_LEVEL, 0, 0, 100); }
    else         { startMs = now; running = true; ledFlash(0, LED_LEVEL, 0, 100); }
    dirty = true;
  }
  if (b & EV_SHORT) {
    if (running) {
      memmove(&laps[1], &laps[0], 3 * sizeof(uint32_t));
      laps[0] = elapsed(now);
      if (nLaps < 4) nLaps++;
      ledFlash(0, 0, LED_LEVEL, 100);
    } else {
      accum = 0; nLaps = 0;
    }
    dirty = true;
  }
  if (running) dirty = true;   // keep the clock ticking
}

void draw(uint32_t now) {
  drawHeader("Stopwatch", C_YELLOW);
  char t[20];
  fmt(t, sizeof(t), elapsed(now));

  canvas.setTextDatum(textdatum_t::middle_center);
  canvas.setFont(&fonts::Font7);
  canvas.setTextSize(0.8f);
  canvas.setTextColor(running ? C_YELLOW : C_TEXT);
  canvas.drawString(t, W / 2, 100);
  canvas.setTextSize(1);

  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(running ? C_GREEN : C_DIM);
  canvas.drawString(running ? "RUNNING" : (elapsed(now) ? "PAUSED" : "READY"), W / 2, 145);

  for (int i = 0; i < nLaps; i++) {
    int y = 185 + i * 26;
    canvas.fillRoundRect(16, y - 11, W - 32, 22, 5, C_PANEL);
    char l[12], v[20];
    snprintf(l, sizeof(l), "Lap %d", i + 1);
    fmt(v, sizeof(v), laps[i]);
    canvas.setTextColor(C_DIM);
    canvas.setTextDatum(textdatum_t::middle_left);
    canvas.drawString(l, 26, y);
    canvas.setTextColor(C_TEXT);
    canvas.setTextDatum(textdatum_t::middle_right);
    canvas.drawString(v, W - 26, y);
  }

  drawFooter(running ? "A: stop" : "A: start", running ? "B: lap" : "B: reset");
}
}  // namespace stopwatch

// ======================================================================
//  APP: Wi-Fi scanner
// ======================================================================
namespace wifiscan {
constexpr int VIS = 8, ROW_H = 30;
int count = 0;
bool scanning = false;
int scroll = 0;
int idx[64];

void startScan() {
  WiFi.scanDelete();
  WiFi.scanNetworks(true);
  scanning = true; count = 0; scroll = 0;
  dirty = true;
}

void enter() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  startScan();
}

void leave() {
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);
}

void update(uint8_t a, uint8_t b, uint32_t now) {
  if (scanning) {
    int r = WiFi.scanComplete();
    if (r >= 0) {
      count = r > 64 ? 64 : r;
      for (int i = 0; i < count; i++) idx[i] = i;
      for (int i = 1; i < count; i++)            // sort by signal strength
        for (int j = i; j > 0 && WiFi.RSSI(idx[j]) > WiFi.RSSI(idx[j - 1]); j--) {
          int t = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = t;
        }
      scanning = false;
      dirty = true;
    } else if (r == WIFI_SCAN_FAILED) {
      scanning = false; count = 0; dirty = true;
    } else {
      static uint32_t lastAnim = 0;
      if (now - lastAnim > 150) { lastAnim = now; dirty = true; }
    }
  }
  if ((a & EV_SHORT) && !scanning && count > VIS) {
    scroll++;
    if (scroll > count - VIS) scroll = 0;
    dirty = true;
  }
  if ((b & EV_SHORT) && !scanning) startScan();
}

void bars(int x, int y, int rssi) {
  int n = rssi > -55 ? 4 : rssi > -67 ? 3 : rssi > -75 ? 2 : rssi > -85 ? 1 : 0;
  for (int i = 0; i < 4; i++) {
    int h = 4 + i * 3;
    canvas.fillRect(x + i * 5, y - h, 3, h, i < n ? C_CYAN : C_PANEL);
  }
}

void draw(uint32_t now) {
  char t[24];
  snprintf(t, sizeof(t), scanning ? "Wi-Fi  scanning" : "Wi-Fi  %d found", count);
  drawHeader(t, C_CYAN);

  if (scanning) {
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::FreeSans9pt7b);
    canvas.setTextColor(C_DIM);
    canvas.drawString("Scanning...", W / 2, 140);
    int a = (now / 8) % 360;
    canvas.fillArc(W / 2, 190, 22, 18, a, a + 90, C_CYAN);
  } else if (count == 0) {
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::FreeSans9pt7b);
    canvas.setTextColor(C_DIM);
    canvas.drawString("No networks found", W / 2, 150);
  } else {
    for (int r = 0; r < VIS && scroll + r < count; r++) {
      int i = idx[scroll + r];
      int y = HEADER_H + 6 + r * ROW_H;
      canvas.fillRoundRect(6, y, W - 12, ROW_H - 4, 5, C_PANEL);
      String ssid = WiFi.SSID(i);
      if (ssid.length() == 0) ssid = "(hidden)";
      if (ssid.length() > 18) ssid = ssid.substring(0, 17) + "~";
      canvas.setFont(&fonts::Font2);
      canvas.setTextDatum(textdatum_t::middle_left);
      canvas.setTextColor(C_TEXT);
      canvas.drawString(ssid.c_str(), 14, y + (ROW_H - 4) / 2);
      bool open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
      snprintf(t, sizeof(t), "ch%d %s", WiFi.channel(i), open ? "open" : "");
      canvas.setTextColor(open ? C_YELLOW : C_DIM);
      canvas.setTextDatum(textdatum_t::middle_right);
      canvas.drawString(t, W - 40, y + (ROW_H - 4) / 2);
      bars(W - 34, y + ROW_H - 9, WiFi.RSSI(i));
    }
  }
  drawFooter(count > VIS ? "A: scroll" : "", "B: rescan");
}
}  // namespace wifiscan

// ======================================================================
//  APP: RGB LED
// ======================================================================
namespace ledapp {
void enter() { dirty = true; }
void leave() { prefs.putUChar("led", ledMode); }

void update(uint8_t a, uint8_t b, uint32_t now) {
  if (a & EV_SHORT) { ledMode = (ledMode + LED_MODES - 1) % LED_MODES; dirty = true; }
  if (b & EV_SHORT) { ledMode = (ledMode + 1) % LED_MODES; dirty = true; }
  static uint32_t last = 0;
  if ((ledMode == LED_RAINBOW || ledMode == LED_BREATHE) && now - last > 40) { last = now; dirty = true; }
}

void draw(uint32_t) {
  drawHeader("RGB LED", C_PURPLE);
  // preview: scale the dim LED value up to screen brightness
  auto up = [](uint8_t v) -> uint8_t { int x = v * 255 / LED_LEVEL; return x > 255 ? 255 : x; };
  uint16_t c = rgb(up(ledR), up(ledG), up(ledB));
  canvas.fillCircle(W / 2, 140, 62, C_PANEL);
  if (ledMode == LED_OFF) canvas.drawCircle(W / 2, 140, 50, C_DIM);
  else                    canvas.fillCircle(W / 2, 140, 50, c);

  canvas.setTextDatum(textdatum_t::middle_center);
  canvas.setFont(&fonts::FreeSansBold12pt7b);
  canvas.setTextColor(C_TEXT);
  canvas.drawString(LED_NAMES[ledMode], W / 2, 235);

  for (int i = 0; i < LED_MODES; i++) {          // mode dots
    int x = W / 2 + (i - LED_MODES / 2) * 16;
    if (i == ledMode) canvas.fillCircle(x, 265, 4, C_PURPLE);
    else              canvas.drawCircle(x, 265, 4, C_DIM);
  }
  drawFooter("A: prev", "B: next");
}
}  // namespace ledapp

// ======================================================================
//  APP: Brightness
// ======================================================================
namespace bright {
const uint8_t LEVELS[] = {5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
constexpr int N = sizeof(LEVELS);
int lvl = 8;

void enter() {
  lvl = 0;
  for (int i = 0; i < N; i++) if (LEVELS[i] <= brightness) lvl = i;
  dirty = true;
}
void leave() { prefs.putUChar("bright", brightness); }

void update(uint8_t a, uint8_t b, uint32_t) {
  int old = lvl;
  if ((a & EV_SHORT) && lvl > 0) lvl--;
  if ((b & EV_SHORT) && lvl < N - 1) lvl++;
  if (lvl != old) { brightness = LEVELS[lvl]; blSet(brightness); dirty = true; }
}

void draw(uint32_t) {
  drawHeader("Brightness", C_ORANGE);
  char t[8];
  snprintf(t, sizeof(t), "%d%%", brightness);
  canvas.setTextDatum(textdatum_t::middle_center);
  canvas.setFont(&fonts::FreeSansBold24pt7b);
  canvas.setTextColor(C_TEXT);
  canvas.drawString(t, W / 2, 120);

  int bx = 24, by = 180, bw = W - 48, bh = 22;
  canvas.fillRoundRect(bx, by, bw, bh, 11, C_PANEL);
  canvas.fillRoundRect(bx, by, bw * brightness / 100, bh, 11, C_ORANGE);
  drawFooter("A: dimmer", "B: brighter");
}
}  // namespace bright

// ======================================================================
//  Menu / app switching
// ======================================================================
struct App {
  const char* name;
  const char* desc;
  uint16_t color;
  void (*enter)();
  void (*leave)();
  void (*update)(uint8_t, uint8_t, uint32_t);
  void (*draw)(uint32_t);
};

App apps[] = {
  {"System Info",   "Chip, memory, battery", C_ACCENT, info::enter,      info::leave,      info::update,      info::draw},
  {"Snake",         "Two-button classic",    C_GREEN,  snake::enter,     snake::leave,     snake::update,     snake::draw},
  {"Stopwatch",     "Start, stop, laps",     C_YELLOW, stopwatch::enter, stopwatch::leave, stopwatch::update, stopwatch::draw},
  {"Wi-Fi Scanner", "Nearby networks",       C_CYAN,   wifiscan::enter,  wifiscan::leave,  wifiscan::update,  wifiscan::draw},
  {"RGB LED",       "On-board LED modes",    C_PURPLE, ledapp::enter,    ledapp::leave,    ledapp::update,    ledapp::draw},
  {"Brightness",    "Backlight level",       C_ORANGE, bright::enter,    bright::leave,    bright::update,    bright::draw},
};
constexpr int NUM_APPS = sizeof(apps) / sizeof(apps[0]);

int current = -1;      // -1 = menu
int menuSel = 0;

void openApp(int i) {
  current = i;
  apps[i].enter();
  ledFlash(0, 0, LED_LEVEL, 80);
  dirty = true;
}

void goHome() {
  if (current >= 0) apps[current].leave();
  current = -1;
  dirty = true;
}

void menuUpdate(uint8_t a, uint8_t b) {
  if (a & EV_SHORT) { menuSel = (menuSel + 1) % NUM_APPS; dirty = true; }
  if (a & EV_LONG)  { menuSel = (menuSel + NUM_APPS - 1) % NUM_APPS; dirty = true; }
  if (b & EV_SHORT) openApp(menuSel);
}

void menuDraw(uint32_t now) {
  char clk[12];
  fmtUptime(clk, sizeof(clk), now);
  drawHeader(clk, C_ACCENT);

  const int y0 = HEADER_H + 8, ih = 42;
  for (int i = 0; i < NUM_APPS; i++) {
    int y = y0 + i * ih;
    bool sel = (i == menuSel);
    if (sel) {
      canvas.fillRoundRect(6, y, W - 12, ih - 4, 8, C_PANEL);
      canvas.drawRoundRect(6, y, W - 12, ih - 4, 8, apps[i].color);
    }
    canvas.fillCircle(26, y + (ih - 4) / 2, sel ? 8 : 6, apps[i].color);
    canvas.setTextDatum(textdatum_t::top_left);
    canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextColor(sel ? C_TEXT : C_DIM);
    canvas.drawString(apps[i].name, 46, y + 3);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(C_DIM);
    canvas.drawString(apps[i].desc, 46, y + 20);
    if (sel) {
      int cx = W - 22, cy = y + (ih - 4) / 2;
      canvas.fillTriangle(cx - 4, cy - 6, cx - 4, cy + 6, cx + 4, cy, apps[i].color);
    }
  }
  drawFooter("A: next  (hold: prev)", "B: open");
}

void handleChord(uint32_t now) {
  if (btnA.down && btnB.down) {
    btnA.suppress = btnB.suppress = true;
    btnA.ev &= EV_PRESS;
    btnB.ev &= EV_PRESS;
    uint32_t since = btnA.tDown > btnB.tDown ? btnA.tDown : btnB.tDown;
    if (!chordFired && now - since >= CHORD_MS) {
      chordFired = true;
      if (current >= 0) goHome();
    }
  } else if (!btnA.down && !btnB.down) {
    chordFired = false;
  }
}

// ======================================================================
//  Setup / loop
// ======================================================================
void render(uint32_t now) {
  canvas.fillScreen(C_BG);
  if (current < 0) menuDraw(now);
  else             apps[current].draw(now);
  canvas.pushSprite(0, 0);
}

void splash() {
  canvas.fillScreen(C_BG);
  canvas.setTextDatum(textdatum_t::middle_center);
  canvas.setFont(&fonts::FreeSansBold18pt7b);
  canvas.setTextColor(C_ACCENT);
  canvas.drawString("ES3N28P", W / 2, 130);
  canvas.setFont(&fonts::FreeSans9pt7b);
  canvas.setTextColor(C_DIM);
  canvas.drawString("ESP32-S3  |  2.8\"  |  240x320", W / 2, 170);
  canvas.setFont(&fonts::Font2);
  canvas.drawString("two-button firmware", W / 2, 200);
  canvas.pushSprite(0, 0);
  for (int i = 0; i < 360; i += 6) {             // short LED sweep
    uint8_t r, g, b;
    hsv(i, LED_LEVEL, r, g, b);
    ledWrite(r, g, b);
    delay(15);
  }
  ledWrite(0, 0, 0);
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_AMP_EN, OUTPUT);
  digitalWrite(PIN_AMP_EN, HIGH);                // keep the speaker amp off (no hiss)

  pinMode(PIN_BTN_A, INPUT_PULLUP);
  pinMode(PIN_BTN_B, INPUT_PULLUP);
  pinMode(PIN_BTN_BOOT, INPUT_PULLUP);

  prefs.begin("fw", false);
  brightness = prefs.getUChar("bright", 80);
  ledMode = prefs.getUChar("led", LED_OFF) % LED_MODES;

  tft.init();
  tft.setRotation(0);                            // portrait, USB-C on the right edge
  tft.fillScreen(C_BG);
  blInit();
  blSet(brightness);

  // Full-screen framebuffer: 16-bit in PSRAM, or 8-bit in internal RAM as fallback
  canvas.setColorDepth(16);
  canvas.setPsram(true);
  if (!canvas.createSprite(W, H)) {
    canvas.setPsram(false);
    canvas.setColorDepth(8);
    canvas.createSprite(W, H);
    Serial.println("PSRAM sprite failed - using 8-bit framebuffer");
  }
  canvas.setTextWrap(false);

  analogReadResolution(12);
  batUpdate(millis(), true);
  randomSeed(esp_random());

  splash();
  delay(600);
  dirty = true;
}

void loop() {
  uint32_t now = millis();

  btnUpdate(btnA, now);
  btnUpdate(btnB, now);
  handleChord(now);

  uint8_t a = btnA.ev, b = btnB.ev;
  if (current >= 0 && (b & EV_LONG)) {           // hold B = back
    goHome();
    a = b = 0;
  }

  if (current < 0) menuUpdate(a, b);
  else             apps[current].update(a, b, now);

  ledService(now);
  batUpdate(now);

  static uint32_t lastSec = 0;
  if (now / 1000 != lastSec) { lastSec = now / 1000; dirty = true; }   // clock + battery

  static uint32_t lastFrame = 0;
  if (dirty && now - lastFrame >= FRAME_MS) {
    lastFrame = now;
    dirty = false;
    render(now);
  }
  delay(1);
}
