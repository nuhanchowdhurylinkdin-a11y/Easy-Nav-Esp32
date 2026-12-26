#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <math.h>

#define TFT_CS   5
#define TFT_DC   16
#define TFT_RST  17
#define TFT_BLK  4

Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);

struct Theme {
  uint16_t bg, thinRoad, boldRoad, route, text;
  const char *name;
};
Theme lightTheme, darkTheme;

// ---------- Road width (pixel) ----------
const int THIN_W  = 3;
const int BOLD_W  = 9;
const int ROUTE_W = 11;

// ---------- Map data: x,y pairs. Screen = 240 x 280 ----------
// Bold roads
const int16_t bold1[] = {0,205, 70,195, 120,190, 240,170};
const int16_t bold2[] = {120,280, 120,190, 125,120, 170,80, 180,0};
const int16_t bold3[] = {0,70, 60,85, 125,120, 240,125};

// Thin roads
const int16_t thin1[] = {40,0, 60,85, 70,195, 55,280};
const int16_t thin2[] = {0,140, 65,140, 123,150};
const int16_t thin3[] = {170,80, 240,65};
const int16_t thin4[] = {185,125, 190,178, 200,280};
const int16_t thin5[] = {0,250, 57,245, 120,240, 198,245, 240,235};
const int16_t thin6[] = {60,40, 110,45, 177,35};
const int16_t thin7[] = {110,45, 105,108};

// Destination route (blue)
const int16_t route[] = {120,258, 120,190, 125,120, 170,80, 176,40};

#define COUNT(a) (sizeof(a) / sizeof(a[0]) / 2)

// Thick polyline with round joints
void thickPath(const int16_t *p, int n, int w, uint16_t color) {
  float r = w / 2.0;
  for (int i = 0; i < n - 1; i++) {
    int x0 = p[i * 2],     y0 = p[i * 2 + 1];
    int x1 = p[i * 2 + 2], y1 = p[i * 2 + 3];
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrt(dx * dx + dy * dy);
    if (len == 0) continue;
    int ox = lround(-dy / len * r);
    int oy = lround(dx / len * r);

    tft.fillTriangle(x0 + ox, y0 + oy, x0 - ox, y0 - oy, x1 + ox, y1 + oy, color);
    tft.fillTriangle(x0 - ox, y0 - oy, x1 - ox, y1 - oy, x1 + ox, y1 + oy, color);
    tft.fillCircle(x0, y0, w / 2, color);
    tft.fillCircle(x1, y1, w / 2, color);
  }
}

void drawMap(const Theme &t) {
  tft.fillScreen(t.bg);

  thickPath(thin1, COUNT(thin1), THIN_W, t.thinRoad);
  thickPath(thin2, COUNT(thin2), THIN_W, t.thinRoad);
  thickPath(thin3, COUNT(thin3), THIN_W, t.thinRoad);
  thickPath(thin4, COUNT(thin4), THIN_W, t.thinRoad);
  thickPath(thin5, COUNT(thin5), THIN_W, t.thinRoad);
  thickPath(thin6, COUNT(thin6), THIN_W, t.thinRoad);
  thickPath(thin7, COUNT(thin7), THIN_W, t.thinRoad);

  thickPath(bold1, COUNT(bold1), BOLD_W, t.boldRoad);
  thickPath(bold2, COUNT(bold2), BOLD_W, t.boldRoad);
  thickPath(bold3, COUNT(bold3), BOLD_W, t.boldRoad);

  thickPath(route, COUNT(route), ROUTE_W, t.route);

  // Current position
  tft.fillCircle(120, 258, 13, ST77XX_WHITE);
  tft.fillCircle(120, 258, 10, t.route);
  tft.fillTriangle(120, 251, 114, 263, 126, 263, ST77XX_WHITE);

  // Destination pin
  uint16_t red = tft.color565(230, 50, 50);
  tft.fillTriangle(167, 27, 185, 27, 176, 42, red);
  tft.fillCircle(176, 23, 10, red);
  tft.fillCircle(176, 23, 4, ST77XX_WHITE);

  // Theme label
  tft.setTextSize(2);
  tft.setTextColor(t.text, t.bg);
  tft.setCursor(20, 14);
  tft.print(t.name);
}

void setup() {
  pinMode(TFT_BLK, OUTPUT);
  digitalWrite(TFT_BLK, HIGH);

  tft.init(240, 280);
  tft.setRotation(0);
  tft.setSPISpeed(40000000);  // noise hole 20000000 din

  lightTheme = {
    tft.color565(245, 243, 238),  // background
    tft.color565(185, 185, 185),  // thin road
    tft.color565(140, 140, 145),  // bold road
    tft.color565(20, 100, 240),   // route
    tft.color565(40, 40, 40),     // text
    "LIGHT"
  };

  darkTheme = {
    tft.color565(18, 22, 30),
    tft.color565(70, 75, 85),
    tft.color565(115, 120, 132),
    tft.color565(30, 130, 255),
    tft.color565(230, 230, 230),
    "DARK"
  };
}

void loop() {
  drawMap(lightTheme);
  delay(5000);
  drawMap(darkTheme);
  delay(5000);
}