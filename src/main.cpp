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

// ---------- Local map coordinates in metres (x east, y north) ----------
// The car stays at the screen center. This fake map is the first renderer
// input; later the same data shape will be filled from the phone protocol.
struct MapPoint {
  float x;
  float y;
};

struct MapViewport {
  float metersPerPixel;
  int16_t centerX;
  int16_t centerY;

  bool project(const MapPoint &point, int16_t &screenX, int16_t &screenY) const {
    screenX = centerX + lround(point.x / metersPerPixel);
    screenY = centerY - lround(point.y / metersPerPixel);
    return screenX >= -20 && screenX <= 260 && screenY >= -20 && screenY <= 300;
  }
};

const MapViewport viewport = {1.25f, 120, 165};

const MapPoint bold1[] = {{-150,-45}, {-60,-25}, {0,-15}, {150,10}};
const MapPoint bold2[] = {{0,-145}, {0,-15}, {10,70}, {65,115}, {75,165}};
const MapPoint bold3[] = {{-150,95}, {-75,75}, {10,70}, {150,65}};
const MapPoint thin1[] = {{-100,165}, {-75,75}, {-60,-25}, {-85,-145}};
const MapPoint thin2[] = {{-150,25}, {-70,25}, {5,10}};
const MapPoint thin3[] = {{65,115}, {95,165}};
const MapPoint thin4[] = {{80,65}, {85,-10}, {100,-145}};
const MapPoint thin5[] = {{-150,-115}, {-80,-110}, {0,-105}, {95,-110}, {150,-100}};
const MapPoint thin6[] = {{-75,135}, {-15,130}, {70,140}};
const MapPoint thin7[] = {{-15,130}, {-20,85}};
const MapPoint route[] = {{0,0}, {0,-15}, {10,70}, {65,115}, {72,145}};

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

// Thick polyline with round joints, projected from local metres to pixels.
void thickPath(const MapPoint *points, int count, int width, uint16_t color) {
  const float radius = width / 2.0f;
  for (int i = 0; i < count - 1; i++) {
    int16_t x0, y0, x1, y1;
    if (!viewport.project(points[i], x0, y0) ||
        !viewport.project(points[i + 1], x1, y1)) continue;

    float dx = x1 - x0, dy = y1 - y0;
    float length = sqrt(dx * dx + dy * dy);
    if (length == 0) continue;
    int ox = lround(-dy / length * radius);
    int oy = lround(dx / length * radius);

    tft.fillTriangle(x0 + ox, y0 + oy, x0 - ox, y0 - oy, x1 + ox, y1 + oy, color);
    tft.fillTriangle(x0 - ox, y0 - oy, x1 - ox, y1 - oy, x1 + ox, y1 + oy, color);
    tft.fillCircle(x0, y0, width / 2, color);
    tft.fillCircle(x1, y1, width / 2, color);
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

  // Current position is the local map origin and stays centered.
  const int16_t carX = viewport.centerX;
  const int16_t carY = viewport.centerY;
  tft.fillCircle(carX, carY, 13, ST77XX_WHITE);
  tft.fillCircle(carX, carY, 10, t.route);
  tft.fillTriangle(carX, carY - 8, carX - 6, carY + 5,
                   carX + 6, carY + 5, ST77XX_WHITE);

  // Destination marker follows the projected route endpoint.
  int16_t destinationX, destinationY;
  if (viewport.project(route[COUNT(route) - 1], destinationX, destinationY)) {
    uint16_t red = tft.color565(230, 50, 50);
    tft.fillTriangle(destinationX - 9, destinationY - 4,
                     destinationX + 9, destinationY - 4,
                     destinationX, destinationY + 11, red);
    tft.fillCircle(destinationX, destinationY - 8, 10, red);
    tft.fillCircle(destinationX, destinationY - 8, 4, ST77XX_WHITE);
  }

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