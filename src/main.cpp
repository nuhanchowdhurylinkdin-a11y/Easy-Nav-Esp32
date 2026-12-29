#include <Arduino.h>
// Core 0: Wi-Fi + TCP receive.  Core 1: JPEG decode + TFT.
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <JPEGDEC.h>

#define TFT_CS   5
#define TFT_DC   16
#define TFT_RST  17
#define TFT_BLK  4

struct Frame { uint8_t index; uint32_t id; size_t length; uint32_t generation; };

const size_t MAX_JPEG = 24 * 1024;
const int LOW_W = 120, LOW_H = 140;
const int HIGH_W = 160, HIGH_H = 186;
const int SCREEN_W = 240, SCREEN_H = 280;
const uint32_t FRAME_US = 1000000UL / 24;   // Maximum vector frame rate: 24 FPS.
const bool SMOOTH_MOTION = true;            // Interpolate between position updates.
const uint32_t MAX_SMOOTH_MS = 250;
const float SNAP_DISTANCE_M = 150.0f;       // Snap instead of interpolating larger jumps.
const bool VECTOR_12BIT = true;             // Reduces vector-mode SPI payload by 25%.
// ---------- Zoom: lower metres-per-pixel values zoom in. ----------
const float BASE_M_PER_PX = 0.70f;          // Base scale while stationary.
const float SPEED_ZOOM_GAIN = 0.015f;       // Zoom out gradually as speed increases.
const float SPEED_ZOOM_MAX = 1.8f;          // Maximum speed-based zoom-out factor.
const float ZOOM_STEP = 1.35f;              // Scale multiplier per zoom step.
const float MIN_M_PER_PX = 0.25f, MAX_M_PER_PX = 7.0f;
const uint32_t SPI_HZ = 80000000;

Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
GFXcanvas8 *mapCanvas = nullptr;
JPEGDEC jpeg;
uint8_t *jpegBuf[2];
// Shared 67,200-byte buffer: 8-bit vector canvas or decoded RGB565 image.
uint16_t *small = nullptr;
static_assert(HIGH_W * HIGH_H * 2 <= SCREEN_W * SCREEN_H, "image exceeds shared buffer");
uint16_t outRows[480];
volatile int sourceWidth = LOW_W, sourceHeight = LOW_H;
enum RenderMode : uint8_t { IMAGE_MODE, VECTOR_MODE };
volatile RenderMode renderMode = IMAGE_MODE;
volatile bool bikeMode = false, darkMode = false;
volatile bool vectorDirty = false;

struct MapPoint { float x, y; };
struct RoadLine { uint8_t roadClass, count; MapPoint points[24]; };
const uint8_t MAX_ROADS = 24, MAX_ROUTE_POINTS = 64;

enum MapColor : uint8_t {
  COLOR_BG, COLOR_THIN_ROAD, COLOR_BOLD_ROAD, COLOR_ROUTE, COLOR_TEXT,
  COLOR_DESTINATION, COLOR_WHITE, COLOR_TRAVELLED
};
uint16_t lightPalette[8], darkPalette[8];
uint16_t flushPalette[8];
struct Theme {
  uint16_t bg, thinRoad, boldRoad, route, text;
  const char *name;
};
Theme lightTheme, darkTheme;
const int THIN_W = 3, BOLD_W = 9, ROUTE_W = 11;

struct MapViewport {
  float metersPerPixel;
  int16_t centerX, carY;
  float originX, originY, headingDegrees;
  float sinH, cosH;
  void setHeading(float degrees) {
    headingDegrees = degrees;
    const float radians = degrees * (float)DEG_TO_RAD;
    sinH = sinf(radians);
    cosH = cosf(radians);
  }
  void projectF(const MapPoint &point, float &screenX, float &screenY) const {
    const float east = point.x - originX;
    const float north = point.y - originY;
    screenX = centerX + (east * cosH - north * sinH) / metersPerPixel;
    screenY = carY - (east * sinH + north * cosH) / metersPerPixel;
  }
  void project(const MapPoint &point, int16_t &screenX, int16_t &screenY) const {
    float x, y;
    projectF(point, x, y);
    screenX = lroundf(fminf(30000.0f, fmaxf(-30000.0f, x)));
    screenY = lroundf(fminf(30000.0f, fmaxf(-30000.0f, y)));
  }
};
MapViewport viewport = {1.25f, 120, 196, 0, 0, 0, 0, 1};
float routeCumulativeMeters[MAX_ROUTE_POINTS];
float routeProgressMeters = 0;
float drawProgressMeters = 0;
int8_t manualZoomSteps = 0;

RoadLine roads[MAX_ROADS];
MapPoint routePoints[MAX_ROUTE_POINTS];
// Incoming map data is staged here and replaces the live map when E arrives.
RoadLine newRoads[MAX_ROADS];
MapPoint newRoute[MAX_ROUTE_POINTS];
uint8_t newRoadCount = 0, newRouteCount = 0;
bool poseSinceMapStart = false;
uint32_t flushSpiUs = 0;
volatile bool receivingMap = false, mapComplete = false;
volatile uint8_t roadCount = 0, routeCount = 0;
float carX = 0, carY = 0;

struct Pose { float x, y, heading, speed, progress; };
// The network task publishes poses; the render task copies them under poseMux.
struct PoseMailbox { Pose pose; uint32_t intervalMs; bool snap; };
PoseMailbox mailbox = {{0, 0, 0, 0, 0}, 0, true};
portMUX_TYPE poseMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t lastPoseAt = 0;
TaskHandle_t renderTask = nullptr;
volatile uint32_t poseCount = 0, poseMaxGapMs = 0;   // diagnostics
uint32_t mapStartedAt = 0;

QueueHandle_t freeQ, readyQ, ackQ;
SemaphoreHandle_t renderMutex = nullptr;
volatile uint32_t generation = 0;     // Incremented to invalidate queued frames.
volatile bool statusDirty = true;
const char *volatile statusText = "WAIT PHONE";

// ---------- Network task state ----------
WiFiClient phone;
WebServer portal(3333);
Preferences prefs;
String ssid, password;
bool portalOn = false, resting = false, tcpUp = false;
volatile bool wifiDropped = false;
uint32_t wifiStateAt = 0, offlineSince = 0, lastTcpTry = 0;
char line[1024];
size_t lineLen = 0;
bool lineOverflow = false;
int rx = -1;                          // Buffer currently receiving a frame.
uint32_t rxId = 0;
size_t rxLen = 0, rxExpected = 0;

struct RenderStateLock {
  bool locked;
  explicit RenderStateLock(bool acquire) : locked(acquire && renderMutex != nullptr) {
    if (locked) xSemaphoreTake(renderMutex, portMAX_DELAY);
  }
  ~RenderStateLock() {
    if (locked) xSemaphoreGive(renderMutex);
  }
};

void wakeRenderer() { if (renderTask != nullptr) xTaskNotifyGive(renderTask); }

void showStatus(const char *text) { statusText = text; statusDirty = true; wakeRenderer(); }

void requestRender() { vectorDirty = true; wakeRenderer(); }

// Keep only the newest pose; newer updates replace unrendered ones.
void publishPose(float x, float y, float heading, float speed, bool snap) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&poseMux);
  mailbox.pose = {x, y, heading, speed, routeProgressMeters};
  mailbox.intervalMs = now - lastPoseAt;
  if (snap) mailbox.snap = true;      // Preserve snap until the render task consumes it.
  vectorDirty = true;
  portEXIT_CRITICAL(&poseMux);
  poseCount = poseCount + 1;
  if (lastPoseAt != 0 && now - lastPoseAt > poseMaxGapMs) poseMaxGapMs = now - lastPoseAt;
  lastPoseAt = now;
  wakeRenderer();
}

// Allocate once at boot; mode switches do not allocate or free the shared canvas.
bool allocateBuffers() {
  mapCanvas = new GFXcanvas8(SCREEN_W, SCREEN_H);
  if (mapCanvas == nullptr || mapCanvas->getBuffer() == nullptr) return false;
  small = (uint16_t *)mapCanvas->getBuffer();
  jpegBuf[0] = (uint8_t *)malloc(MAX_JPEG);
  jpegBuf[1] = (uint8_t *)malloc(MAX_JPEG);
  return jpegBuf[0] != nullptr && jpegBuf[1] != nullptr;
}

void logHeap(const char *tag) {
  Serial.printf("%s free=%u largest=%u min=%u\n", tag, (unsigned)ESP.getFreeHeap(),
                (unsigned)ESP.getMaxAllocHeap(), (unsigned)ESP.getMinFreeHeap());
}

void reply(const char *text) { if (phone.connected()) phone.println(text); }

void ackFrame(uint32_t id) {
  char out[24];
  snprintf(out, sizeof(out), "OK F,%lu", (unsigned long)id);
  reply(out);
}

void safeRestart() {
  phone.stop();
  WiFi.disconnect(true, false);
  delay(500);
  ESP.restart();
}

void releaseRx() {
  if (rx < 0) return;
  uint8_t index = rx;
  xQueueSend(freeQ, &index, 0);
  rx = -1;
}

void dropFrames() {
  generation = generation + 1;
  releaseRx();
  Frame old;
  if (xQueueReceive(readyQ, &old, 0)) xQueueSend(freeQ, &old.index, 0);
}

int b64(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

bool appendChunk(const char *s) {
  uint32_t acc = 0;
  int bits = 0;
  for (; *s && *s != '='; s++) {
    int v = b64(*s);
    if (v < 0) return false;
    acc = (acc << 6) | v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (rxLen >= MAX_JPEG) return false;
      jpegBuf[rx][rxLen++] = acc >> bits;
    }
  }
  return true;
}

bool parseGeometry(char *text, MapPoint *points, uint8_t capacity,
                   uint8_t &count, bool hasClass, uint8_t &roadClass,
                   uint8_t minimum = 2) {
  count = 0;
  char *save = nullptr;
  char *token = strtok_r(text, ",", &save);
  if (!token) return false;
  if (hasClass) {
    token = strtok_r(nullptr, ",", &save);
    if (!token || (strcmp(token, "1") != 0 && strcmp(token, "2") != 0)) return false;
    roadClass = (uint8_t)(token[0] - '0');
  }
  while (true) {
    char *xToken = strtok_r(nullptr, ",", &save);
    if (!xToken) break;
    char *yToken = strtok_r(nullptr, ",", &save);
    if (!yToken || count >= capacity) return false;
    char *endX = nullptr, *endY = nullptr;
    const float x = strtof(xToken, &endX);
    const float y = strtof(yToken, &endY);
    if (endX == xToken || *endX || endY == yToken || *endY ||
        !isfinite(x) || !isfinite(y) || fabsf(x) > 100000 || fabsf(y) > 100000) {
      return false;
    }
    points[count++] = {x, y};
  }
  return count >= minimum;
}

// ---------- Fast road rasterizer writing directly to the canvas buffer. ----------
#define FAST_CODE __attribute__((optimize("O3")))
int16_t spanMin[SCREEN_H], spanMax[SCREEN_H];

FAST_CODE inline void fillSpan(uint8_t *canvas, int y, int x0, int x1, uint8_t color) {
  if (x0 < 0) x0 = 0;
  if (x1 >= SCREEN_W) x1 = SCREEN_W - 1;
  if (x0 <= x1) memset(canvas + y * SCREEN_W + x0, color, x1 - x0 + 1);
}

FAST_CODE void fillQuad(uint8_t *canvas, const int *xs, const int *ys, uint8_t color) {
  int top = ys[0], bottom = ys[0];
  for (int i = 1; i < 4; i++) { top = min(top, ys[i]); bottom = max(bottom, ys[i]); }
  top = max(top, 0);
  bottom = min(bottom, SCREEN_H - 1);
  if (top > bottom) return;
  for (int y = top; y <= bottom; y++) { spanMin[y] = 32000; spanMax[y] = -32000; }
  for (int i = 0; i < 4; i++) {
    int xa = xs[i], ya = ys[i], xb = xs[(i + 1) & 3], yb = ys[(i + 1) & 3];
    if (ya > yb) { const int tx = xa, ty = ya; xa = xb; ya = yb; xb = tx; yb = ty; }
    if (ya == yb) {
      if (ya < top || ya > bottom) continue;
      spanMin[ya] = min((int)spanMin[ya], min(xa, xb));
      spanMax[ya] = max((int)spanMax[ya], max(xa, xb));
      continue;
    }
    const float slope = (float)(xb - xa) / (yb - ya);
    const int from = max(ya, top), to = min(yb, bottom);
    float x = xa + slope * (from - ya) + 0.5f;
    for (int y = from; y <= to; y++, x += slope) {
      const int xi = (int)floorf(x);
      if (xi < spanMin[y]) spanMin[y] = xi;
      if (xi > spanMax[y]) spanMax[y] = xi;
    }
  }
  for (int y = top; y <= bottom; y++) fillSpan(canvas, y, spanMin[y], spanMax[y], color);
}

FAST_CODE void fillDisc(uint8_t *canvas, int cx, int cy, int r, uint8_t color) {
  static int cachedR = -1;
  static uint8_t half[16];
  if (r != cachedR) {
    for (int dy = 0; dy <= r; dy++) half[dy] = (uint8_t)sqrtf((float)(r * r + r - dy * dy));
    cachedR = r;
  }
  for (int dy = -r; dy <= r; dy++) {
    const int y = cy + dy;
    if (y < 0 || y >= SCREEN_H) continue;
    const int w = half[dy < 0 ? -dy : dy];
    fillSpan(canvas, y, cx - w, cx + w, color);
  }
}

// Clip a segment to the screen plus margin; return false when fully outside.
bool clipSegment(float &x0, float &y0, float &x1, float &y1) {
  const float dx = x1 - x0, dy = y1 - y0, m = 20.0f;
  const float p[4] = {-dx, dx, -dy, dy};
  const float q[4] = {x0 + m, SCREEN_W + m - x0, y0 + m, SCREEN_H + m - y0};
  float t0 = 0.0f, t1 = 1.0f;
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0) { if (q[i] < 0) return false; continue; }
    const float t = q[i] / p[i];
    if (p[i] < 0) { if (t > t1) return false; if (t > t0) t0 = t; }
    else          { if (t < t0) return false; if (t < t1) t1 = t; }
  }
  x1 = x0 + t1 * dx; y1 = y0 + t1 * dy;
  x0 += t0 * dx;     y0 += t0 * dy;
  return true;
}

void thickPath(Adafruit_GFX &surface, const MapPoint *points, int count,
               int width, uint16_t color) {
  if (count < 2) return;
  (void)surface;
  uint8_t *canvas = mapCanvas->getBuffer();
  const float radius = width / 2.0f;
  float px, py;
  viewport.projectF(points[0], px, py);
  bool startCapDrawn = false;
  for (int i = 1; i < count; i++) {
    float nx, ny;
    viewport.projectF(points[i], nx, ny);
    float ax = px, ay = py, bx = nx, by = ny;
    px = nx; py = ny;
    if (!clipSegment(ax, ay, bx, by)) { startCapDrawn = false; continue; }
    const int x0 = lroundf(ax), y0 = lroundf(ay), x1 = lroundf(bx), y1 = lroundf(by);
    const float dx = x1 - x0, dy = y1 - y0;
    const float length = sqrtf(dx * dx + dy * dy);
    if (length == 0) continue;
    const int ox = lroundf(-dy / length * radius);
    const int oy = lroundf(dx / length * radius);
    const int xs[4] = {x0 + ox, x1 + ox, x1 - ox, x0 - ox};
    const int ys[4] = {y0 + oy, y1 + oy, y1 - oy, y0 - oy};
    fillQuad(canvas, xs, ys, (uint8_t)color);
    if (!startCapDrawn) fillDisc(canvas, x0, y0, width / 2, (uint8_t)color);
    fillDisc(canvas, x1, y1, width / 2, (uint8_t)color);
    startCapDrawn = true;
  }
}

void drawRoadLayer(Adafruit_GFX &surface) {
  for (uint8_t i = 0; i < roadCount; i++) {
    const bool majorRoad = roads[i].roadClass == 2;
    thickPath(surface, roads[i].points, roads[i].count,
              majorRoad ? BOLD_W : THIN_W,
              majorRoad ? lightTheme.boldRoad : lightTheme.thinRoad);
  }
  if (routeCount < 2) return;
  MapPoint segment[2];
  for (uint8_t i = 0; i + 1 < routeCount; i++) {
    const MapPoint &start = routePoints[i];
    const MapPoint &end = routePoints[i + 1];
    const float segmentStart = routeCumulativeMeters[i];
    const float segmentEnd = routeCumulativeMeters[i + 1];
    if (drawProgressMeters >= segmentEnd) {
      segment[0] = start; segment[1] = end;
      thickPath(surface, segment, 2, ROUTE_W, COLOR_TRAVELLED);
    } else if (drawProgressMeters > segmentStart) {
      const float ratio = (drawProgressMeters - segmentStart) /
                          (segmentEnd - segmentStart);
      const MapPoint split = {
        start.x + (end.x - start.x) * ratio,
        start.y + (end.y - start.y) * ratio
      };
      segment[0] = start; segment[1] = split;
      thickPath(surface, segment, 2, ROUTE_W, COLOR_TRAVELLED);
      segment[0] = split; segment[1] = end;
      thickPath(surface, segment, 2, ROUTE_W, lightTheme.route);
    } else {
      segment[0] = start; segment[1] = end;
      thickPath(surface, segment, 2, ROUTE_W, lightTheme.route);
    }
  }
}

void rebuildRouteDistances() {
  routeProgressMeters = 0;
  if (routeCount == 0) return;
  routeCumulativeMeters[0] = 0;
  for (uint8_t i = 1; i < routeCount; i++) {
    const float dx = routePoints[i].x - routePoints[i - 1].x;
    const float dy = routePoints[i].y - routePoints[i - 1].y;
    routeCumulativeMeters[i] = routeCumulativeMeters[i - 1] + sqrtf(dx * dx + dy * dy);
  }
}

void updateRouteProgress(float x, float y) {
  if (routeCount < 2) return;
  const float startX = x - routePoints[0].x;
  const float startY = y - routePoints[0].y;
  if (routeProgressMeters > 20 && startX * startX + startY * startY < 225) {
    routeProgressMeters = 0;
  }
  float closestDistanceSquared = INFINITY;
  float closestProgress = routeProgressMeters;
  for (uint8_t i = 0; i + 1 < routeCount; i++) {
    const MapPoint &a = routePoints[i], &b = routePoints[i + 1];
    const float dx = b.x - a.x, dy = b.y - a.y;
    const float lengthSquared = dx * dx + dy * dy;
    if (lengthSquared <= 0.0001f) continue;
    float t = ((x - a.x) * dx + (y - a.y) * dy) / lengthSquared;
    t = fminf(1.0f, fmaxf(0.0f, t));
    const float ex = x - (a.x + t * dx), ey = y - (a.y + t * dy);
    const float distanceSquared = ex * ex + ey * ey;
    const float progress = routeCumulativeMeters[i] + sqrtf(lengthSquared) * t;
    if (progress + 8 < routeProgressMeters) continue;
    if (distanceSquared < closestDistanceSquared) {
      closestDistanceSquared = distanceSquared;
      closestProgress = progress;
    }
  }
  if (closestDistanceSquared < INFINITY)
    routeProgressMeters = fmaxf(routeProgressMeters, closestProgress);
}

void drawDestination(Adafruit_GFX &surface) {
  if (routeCount == 0) return;
  int16_t x, y;
  viewport.project(routePoints[routeCount - 1], x, y);
  if (x < -12 || x >= 252 || y < -12 || y >= SCREEN_H + 12) return;
  surface.fillTriangle(x - 9, y - 4, x + 9, y - 4, x, y + 11, COLOR_DESTINATION);
  surface.fillCircle(x, y - 8, 10, COLOR_DESTINATION);
  surface.fillCircle(x, y - 8, 4, COLOR_WHITE);
}

void drawCar(Adafruit_GFX &surface, int16_t x, int16_t y, bool bike) {
  surface.fillCircle(x, y, 13, COLOR_WHITE);
  surface.fillCircle(x, y, 10, COLOR_ROUTE);
  if (!bike) {
    surface.fillTriangle(x, y - 13, x - 7, y + 7, x + 7, y + 7, COLOR_WHITE);
    return;
  }
  surface.fillRoundRect(x - 2, y - 9, 4, 7, 2, COLOR_TEXT);
  surface.fillRoundRect(x - 2, y + 2, 4, 7, 2, COLOR_TEXT);
  surface.drawLine(x - 1, y - 3, x - 5, y - 5, COLOR_WHITE);
  surface.drawLine(x - 5, y - 5, x + 4, y - 5, COLOR_WHITE);
  surface.drawLine(x - 1, y - 3, x + 3, y + 4, COLOR_WHITE);
  surface.drawLine(x + 3, y + 4, x - 2, y + 5, COLOR_WHITE);
  surface.drawLine(x - 2, y + 5, x - 1, y - 3, COLOR_WHITE);
  surface.fillCircle(x, y - 1, 2, COLOR_WHITE);
  surface.fillCircle(x, y - 1, 1, COLOR_ROUTE);
}

// ---------- Vector rendering, owned by the render task. ----------
struct FrameStyle { bool dark, bike; };
struct Motion {
  Pose from, to, shown;
  uint32_t startMs = 0, durationMs = 0;
  bool active = false;
} motion;
struct RenderStats {
  uint32_t frames, geometryUs, flushUs, totalUs, maxTotalUs, since;
} stats = {};

float mix(float a, float b, float t) { return a + (b - a) * t; }

// Consume the latest pose and calculate the position for the current frame.
void updateMotion() {
  PoseMailbox next;
  bool fresh;
  portENTER_CRITICAL(&poseMux);
  fresh = vectorDirty;
  next = mailbox;
  mailbox.snap = false;
  vectorDirty = false;
  portEXIT_CRITICAL(&poseMux);

  const uint32_t now = millis();
  if (fresh) {
    const float dx = next.pose.x - motion.shown.x, dy = next.pose.y - motion.shown.y;
    const bool snap = !SMOOTH_MOTION || next.snap ||
                      dx * dx + dy * dy > SNAP_DISTANCE_M * SNAP_DISTANCE_M ||
                      next.pose.progress < motion.shown.progress;
    motion.from = snap ? next.pose : motion.shown;
    motion.to = next.pose;
    motion.startMs = now;
    motion.durationMs = snap ? 0 : min(next.intervalMs, MAX_SMOOTH_MS);
    motion.active = true;
  }
  float t = 1.0f;
  if (motion.durationMs > 0)
    t = fminf(1.0f, (now - motion.startMs) / (float)motion.durationMs);
  float turn = motion.to.heading - motion.from.heading;   // Rotate along the shortest arc.
  if (turn > 180) turn -= 360;
  if (turn < -180) turn += 360;
  motion.shown.x = mix(motion.from.x, motion.to.x, t);
  motion.shown.y = mix(motion.from.y, motion.to.y, t);
  motion.shown.heading = fmodf(motion.from.heading + turn * t + 360.0f, 360.0f);
  motion.shown.speed = mix(motion.from.speed, motion.to.speed, t);
  motion.shown.progress = mix(motion.from.progress, motion.to.progress, t);
  if (t >= 1.0f) motion.active = false;
}

void applyViewport(const Pose &pose) {
  const float speedScale = fminf(SPEED_ZOOM_MAX, fmaxf(1.0f, 1.0f + pose.speed * SPEED_ZOOM_GAIN));
  const float manualScale = powf(ZOOM_STEP, -(float)manualZoomSteps);
  viewport.metersPerPixel = fminf(MAX_M_PER_PX,
      fmaxf(MIN_M_PER_PX, BASE_M_PER_PX * speedScale * manualScale));
  viewport.originX = pose.x;
  viewport.originY = pose.y;
  viewport.setHeading(pose.heading);
  drawProgressMeters = pose.progress;
}

// Call while holding renderMutex.
void drawMap(const FrameStyle &style) {
  const Theme &theme = style.dark ? darkTheme : lightTheme;
  Adafruit_GFX &surface = *mapCanvas;
  surface.fillScreen(theme.bg);
  drawRoadLayer(surface);
  drawDestination(surface);
  drawCar(surface, viewport.centerX, viewport.carY, style.bike);
  surface.setTextSize(2);
  surface.setTextColor(theme.text, theme.bg);
  surface.setCursor(14, 14);
  surface.print(theme.name);
  surface.setCursor(142, 14);
  surface.print("HDG ");
  const int heading = (int)lroundf(viewport.headingDegrees) % 360;
  if (heading < 100) surface.print('0');
  if (heading < 10) surface.print('0');
  surface.print(heading);
}

// Runs without the render lock: only the render task writes this persistent canvas.
// Pack eight palette indices into twelve RGB444 bytes using a pair lookup table.
FAST_CODE void pack12(const uint32_t *source, uint32_t *out, int pixels, const uint32_t *pairs) {
  for (int i = 0; i < pixels; i += 8) {
    const uint32_t a = *source++, b = *source++;
    const uint32_t v0 = pairs[((a & 7) << 3) | ((a >> 8) & 7)];
    const uint32_t v1 = pairs[(((a >> 16) & 7) << 3) | ((a >> 24) & 7)];
    const uint32_t v2 = pairs[((b & 7) << 3) | ((b >> 8) & 7)];
    const uint32_t v3 = pairs[(((b >> 16) & 7) << 3) | ((b >> 24) & 7)];
    *out++ = v0 | (v1 << 24);
    *out++ = (v1 >> 8) | (v2 << 16);
    *out++ = (v2 >> 16) | (v3 << 8);
  }
}

FAST_CODE void flushMapCanvas(const FrameStyle &style) {
  const uint16_t *palette = style.dark ? darkPalette : lightPalette;
  const int ROWS = 8;
  const uint8_t *source = mapCanvas->getBuffer();
  tft.startWrite();
  if (VECTOR_12BIT) {
    for (uint8_t i = 0; i < 8; i++) {     // RGB565 to RGB444.
      const uint16_t c = palette[i];
      flushPalette[i] = ((c >> 12) << 8) | (((c >> 7) & 0x0F) << 4) | ((c >> 1) & 0x0F);
    }
    uint32_t pairs[64];                   // Three bytes encode two pixels.
    for (int a = 0; a < 8; a++)
      for (int b = 0; b < 8; b++) {
        const uint32_t l = flushPalette[a], r = flushPalette[b];
        pairs[(a << 3) | b] = (l >> 4) | ((((l & 0x0F) << 4) | (r >> 8)) << 8) |
                              ((r & 0xFF) << 16);
      }
    static uint32_t packed[SCREEN_W * ROWS * 3 / 8];
    tft.writeCommand(0x3A);               // COLMOD: 12 bits per pixel.
    tft.spiWrite(0x53);
    tft.setAddrWindow(0, 0, SCREEN_W, SCREEN_H);
    for (int y = 0; y < SCREEN_H; y += ROWS) {
      pack12((const uint32_t *)(source + y * SCREEN_W), packed, SCREEN_W * ROWS, pairs);
      const uint32_t w0 = micros();
      SPI.writeBytes((const uint8_t *)packed, sizeof(packed));
      flushSpiUs += micros() - w0;
    }
    tft.writeCommand(0x3A);               // Restore 16-bit mode for images and status screens.
    tft.spiWrite(0x55);
  } else {
    for (uint8_t i = 0; i < 8; i++) flushPalette[i] = __builtin_bswap16(palette[i]);
    static uint16_t block[SCREEN_W * ROWS];
    tft.setAddrWindow(0, 0, SCREEN_W, SCREEN_H);
    for (int y = 0; y < SCREEN_H; y += ROWS) {
      for (int i = 0; i < SCREEN_W * ROWS; i++) block[i] = flushPalette[*source++ & 7];
      tft.writePixels(block, SCREEN_W * ROWS, true, true);
    }
  }
  tft.endWrite();
}

// Read the actual SPI clock without relying on a core-version-specific API.
uint32_t actualSpiHz() {
  const uint32_t reg = SPI.getClockDivider();
  if (reg & 0x80000000UL) return getApbFrequency();
  const uint32_t pre = (reg >> 18) & 0x1FFF, n = (reg >> 12) & 0x3F;
  return getApbFrequency() / ((pre + 1) * (n + 1));
}

void logStats(uint32_t geometryUs, uint32_t flushUs, uint32_t totalUs) {
  if (stats.frames == 0) stats.since = millis();
  stats.frames++;
  stats.geometryUs += geometryUs;
  stats.flushUs += flushUs;
  stats.totalUs += totalUs;
  if (totalUs > stats.maxTotalUs) stats.maxTotalUs = totalUs;
  const uint32_t elapsed = millis() - stats.since;
  if (elapsed < 1000) return;
  const uint32_t n = stats.frames;
  Serial.printf("vec frames=%lu fps=%.1f geom=%.1fms flush=%.1fms total=%.1fms max=%.1fms heap=%u\n",
                (unsigned long)n, n * 1000.0f / elapsed,
                stats.geometryUs / 1000.0f / n, stats.flushUs / 1000.0f / n,
                stats.totalUs / 1000.0f / n, stats.maxTotalUs / 1000.0f,
                (unsigned)ESP.getFreeHeap());
  // Report received P-message rate and the largest gap between updates.
  Serial.printf("  rx p=%.1f/s gap=%ums spi=%uMHz cpu=%uMHz\n",
                poseCount * 1000.0f / elapsed, (unsigned)poseMaxGapMs,
                (unsigned)(actualSpiHz() / 1000000),
                (unsigned)ESP.getCpuFreqMHz());
  // Time spent writing SPI data, excluding color packing.
  Serial.printf("  spiwrite=%.1fms\n", flushSpiUs / 1000.0f / n);
  flushSpiUs = 0;
  poseCount = 0;
  poseMaxGapMs = 0;
  stats = {};
}

// Return true when a frame was rendered.
bool renderVectorMap() {
  const uint32_t t0 = micros();
  xSemaphoreTake(renderMutex, portMAX_DELAY);   // Hold only while drawing geometry.
  if (renderMode != VECTOR_MODE || !mapComplete || routeCount < 2) {
    vectorDirty = false;
    motion.active = false;
    xSemaphoreGive(renderMutex);
    return false;
  }
  updateMotion();
  const FrameStyle style = {darkMode, bikeMode};
  applyViewport(motion.shown);
  drawMap(style);
  xSemaphoreGive(renderMutex);                  // Release before the display flush.
  const uint32_t t1 = micros();
  flushMapCanvas(style);
  const uint32_t t2 = micros();
  logStats(t1 - t0, t2 - t1, t2 - t0);
  return true;
}

void setDisplayTheme(bool dark) {
  darkMode = dark;
  if (renderMode != VECTOR_MODE) return;
  if (mapComplete && routeCount >= 2) requestRender();
  else showStatus("WAIT ROUTE");
}

void handleLine() {
  // P, Z, and C updates do not wait for a render lock.
  const bool changesRenderState = strncmp(line, "CFG,", 4) == 0 ||
      strcmp(line, "X") == 0 || strcmp(line, "E") == 0;
  RenderStateLock stateLock(changesRenderState);
  if (strncmp(line, "CFG,", 4) == 0) {
    char mode = 0, vehicle = 0, theme = 0;
    int width = 0;
    if (sscanf(line, "CFG,%c,%d,%c,%c", &mode, &width, &vehicle, &theme) != 4 ||
        (mode != 'I' && mode != 'V') ||
        (width != LOW_W && width != HIGH_W) ||
        (vehicle != 'C' && vehicle != 'B') || (theme != 'L' && theme != 'D')) {
      reply("ERR: invalid CFG");
      return;
    }
    dropFrames();
    const RenderMode requestedMode = mode == 'I' ? IMAGE_MODE : VECTOR_MODE;
    const bool modeChanged = requestedMode != renderMode;
    if (modeChanged) {
      receivingMap = false;
      mapComplete = false;
      roadCount = 0;
      routeCount = 0;
      routeProgressMeters = 0;
    }
    renderMode = requestedMode;
    sourceWidth = mode == 'V' ? 240 : width;
    sourceHeight = mode == 'V' ? 280 : (width == LOW_W ? LOW_H : HIGH_H);
    bikeMode = vehicle == 'B';
    setDisplayTheme(theme == 'D');
    if (renderMode == VECTOR_MODE && mapComplete) requestRender();
    if (modeChanged) logHeap("mode switched:");
    Serial.printf("CFG applied: mode=%c vehicle=%c theme=%c\n", mode, vehicle, theme);
    reply("OK CFG");
  } else if (strncmp(line, "I,", 2) == 0) {
    if (renderMode != IMAGE_MODE) {
      reply("ERR: image mode disabled");
      return;
    }
    unsigned long id, len;
    releaseRx();
    if (sscanf(line, "I,%lu,%lu", &id, &len) != 2 || len == 0 || len > MAX_JPEG) {
      reply("ERR: invalid JPEG frame header");
      return;
    }
    uint8_t index;
    Frame old;
    if (xQueueReceive(freeQ, &index, 0)) {
      rx = index;
    } else if (xQueueReceive(readyQ, &old, 0)) {
      rx = old.index;                 // Reuse the queued frame buffer that was not drawn.
      ackFrame(old.id);
    } else {
      reply("ERR: busy");
      return;
    }
    rxId = id; rxExpected = len; rxLen = 0;
  } else if (strncmp(line, "J,", 2) == 0) {
    char *end;
    uint32_t id = strtoul(line + 2, &end, 10);
    if (rx < 0 || id != rxId || *end != ',' || !appendChunk(end + 1)) {
      releaseRx();
      reply("ERR: invalid JPEG chunk data");
    }
  } else if (strncmp(line, "F,", 2) == 0) {
    uint32_t id = strtoul(line + 2, nullptr, 10);
    if (rx < 0 || id != rxId || rxLen != rxExpected) {
      releaseRx();
      reply("ERR: incomplete JPEG frame");
      return;
    }
    Frame frame = {(uint8_t)rx, id, rxLen, generation};
    Frame old;
    if (xQueueReceive(readyQ, &old, 0)) {   // Drop the older frame waiting in the queue.
      xQueueSend(freeQ, &old.index, 0);
      ackFrame(old.id);
    }
    xQueueSend(readyQ, &frame, 0);
    rx = -1;
    wakeRenderer();
  } else if (strcmp(line, "X") == 0) {
    dropFrames();
    mapComplete = false;
    receivingMap = false;
    routeCount = 0;
    roadCount = 0;
    vectorDirty = false;
    showStatus("WAIT ROUTE");
    reply("OK X");
  } else if (strcmp(line, "C,D") == 0 || strcmp(line, "C,L") == 0) {
    setDisplayTheme(strcmp(line, "C,D") == 0);
    reply("OK C");
  } else if (strcmp(line, "M") == 0 && renderMode == VECTOR_MODE) {
    newRoadCount = 0;
    newRouteCount = 0;
    receivingMap = true;
    poseSinceMapStart = false;
    mapStartedAt = millis();
    reply("OK M");
  } else if (strncmp(line, "R,", 2) == 0 &&
             renderMode == VECTOR_MODE && receivingMap) {
    if (newRoadCount >= MAX_ROADS) {
      reply("ERR: too many roads");
    } else {
      uint8_t count = 0, roadClass = 0;
      if (!parseGeometry(line, newRoads[newRoadCount].points, 24, count, true, roadClass)) {
        reply("ERR: invalid R geometry");
      } else {
        newRoads[newRoadCount].roadClass = roadClass;
        newRoads[newRoadCount].count = count;
        newRoadCount++;
        reply("OK R");
      }
    }
  } else if (strncmp(line, "N,", 2) == 0 &&
             renderMode == VECTOR_MODE && receivingMap) {
    uint8_t count = 0, ignoredClass = 0;
    if (!parseGeometry(line, newRoute + newRouteCount,
                       MAX_ROUTE_POINTS - newRouteCount, count, false, ignoredClass,
                       newRouteCount == 0 ? 2 : 1)) {
      reply("ERR: invalid N geometry");
    } else {
      newRouteCount += count;
      reply("OK N");
    }
  } else if (strncmp(line, "P,", 2) == 0 && renderMode == VECTOR_MODE) {
    float x, y, heading, speed = 0;
    if (sscanf(line, "P,%f,%f,%f,%f", &x, &y, &heading, &speed) >= 3 &&
        isfinite(x) && isfinite(y) && isfinite(heading) && isfinite(speed)) {
      carX = x;
      carY = y;
      poseSinceMapStart = true;
      float wrapped = fmodf(heading, 360.0f);
      if (wrapped < 0) wrapped += 360.0f;
      if (mapComplete) updateRouteProgress(carX, carY);
      publishPose(x, y, wrapped, fmaxf(0.0f, speed), false);
      reply("OK P");
    } else {
      reply("ERR: invalid P");
    }
  } else if (strncmp(line, "Z,", 2) == 0 && renderMode == VECTOR_MODE) {
    int requested = 0;
    if (sscanf(line, "Z,%d", &requested) == 1) {
      manualZoomSteps = (int8_t)constrain(requested, -4, 4);
      if (mapComplete) requestRender();
      reply("OK Z");
    } else {
      reply("ERR: invalid Z");
    }
  } else if (strcmp(line, "E") == 0 &&
             renderMode == VECTOR_MODE && receivingMap) {
    receivingMap = false;
    memcpy(roads, newRoads, sizeof(RoadLine) * newRoadCount);
    memcpy(routePoints, newRoute, sizeof(MapPoint) * newRouteCount);
    roadCount = newRoadCount;
    routeCount = newRouteCount;
    mapComplete = routeCount >= 2;
    rebuildRouteDistances();
    // If no P arrives between M and E, start from the origin (0, 0).
    if (!poseSinceMapStart) carX = carY = 0;
    updateRouteProgress(carX, carY);
    portENTER_CRITICAL(&poseMux);
    mailbox.pose.x = carX;
    mailbox.pose.y = carY;
    mailbox.pose.progress = routeProgressMeters;
    mailbox.snap = true;
    portEXIT_CRITICAL(&poseMux);
    if (mapComplete) requestRender();
    Serial.printf("Vector map E: roads=%u routePoints=%u complete=%u rx=%ums\n",
                  roadCount, routeCount, mapComplete, (unsigned)(millis() - mapStartedAt));
    if (!mapComplete) showStatus("WAIT ROUTE");
    reply(mapComplete ? "OK E" : "ERR: empty route");
  } else if (strcmp(line, "W,RESET") == 0) {
    reply("OK RESET");
    prefs.clear();
    safeRestart();
  } else if (line[0]) {
    char out[8];
    snprintf(out, sizeof(out), "OK %c", line[0]);
    reply(out);
  }
}

void readPhone() {
  uint8_t chunk[512];
  int n = phone.read(chunk, sizeof(chunk));
  for (int i = 0; i < n; i++) {
    char c = chunk[i];
    if (c == '\r') continue;
    if (c == '\n') {
      line[lineLen] = '\0';
      if (!lineOverflow) handleLine();
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      lineOverflow = true;
    }
  }
}

void startStation() {
  if (!portalOn) WiFi.mode(WIFI_STA);
  wifiDropped = false;
  resting = false;
  wifiStateAt = millis();
  WiFi.begin(ssid.c_str(), password.c_str());
  WiFi.setSleep(false);
}

void startPortal() {
  WiFi.mode(ssid.isEmpty() ? WIFI_AP : WIFI_AP_STA);
  WiFi.softAP("NavSetup");
  portalOn = true;
  portal.on("/", HTTP_GET, []() {
    portal.send(200, "text/html",
      "<h3>NavSetup</h3><form method='post' action='/wifi'>"
      "SSID <input name='ssid'><br>Password <input name='password' type='password'><br>"
      "<button>Save</button></form>");
  });
  portal.on("/wifi", HTTP_POST, []() {
    String s = portal.arg("ssid"), p = portal.arg("password");
    if (s.isEmpty() || s.length() > 32 || p.length() > 63) {
      portal.send(400, "text/plain", "Invalid SSID or password");
      return;
    }
    prefs.putString("ssid", s);
    prefs.putString("password", p);
    portal.send(200, "text/plain", "Saved. Restarting.");
    delay(300);
    safeRestart();
  });
  portal.begin();
}

void networkTask(void *) {
  for (;;) {
    if (portalOn) portal.handleClient();
    const uint32_t now = millis();

    if (WiFi.status() != WL_CONNECTED) {
      if (tcpUp) {
        tcpUp = false;
        phone.stop();
        dropFrames();
        showStatus("WAIT PHONE");
        offlineSince = now;
      }
      if (!ssid.isEmpty()) {
        if (resting) {
          if (now - wifiStateAt >= 8000) startStation();
        } else if (wifiDropped || now - wifiStateAt >= 12000) {
          WiFi.disconnect(!portalOn, false);
          resting = true;
          wifiStateAt = millis();
        }
        if (!portalOn && now - offlineSince >= 120000) startPortal();
      }
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    offlineSince = now;
    if (portalOn) {
      portal.stop();
      WiFi.softAPdisconnect(true);
      portalOn = false;
    }

    if (phone.connected()) {
      uint32_t id;
      while (xQueueReceive(ackQ, &id, 0)) ackFrame(id);
      if (phone.available()) readPhone();
      else vTaskDelay(1);
      continue;
    }

    if (tcpUp) {
      tcpUp = false;
      dropFrames();
      showStatus("WAIT PHONE");
    }
    if (now - lastTcpTry >= 3000) {
      lastTcpTry = now;
      phone.stop();
      if (phone.connect(WiFi.gatewayIP(), 3333)) {
        phone.setNoDelay(true);
        tcpUp = true;
        lineLen = 0;
        lineOverflow = false;
        xQueueReset(ackQ);
        showStatus("WAIT ROUTE");
        reply("HELLO,2");
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------- Core 1: decode + display ----------
int onBlock(JPEGDRAW *d) {
  const int w = min(d->iWidthUsed, sourceWidth - d->x);
  const int h = min(d->iHeight, sourceHeight - d->y);
  if (w <= 0 || h <= 0) return 1;
  for (int row = 0; row < h; row++)
    memcpy(small + (d->y + row) * sourceWidth + d->x,
           d->pPixels + row * d->iWidth, w * 2);
  return 1;
}

void present() {
  tft.startWrite();
  tft.setAddrWindow(0, 0, 240, 280);
  for (int y = 0; y < 280; y++) {
    const int sourceY = y * sourceHeight / 280;
    const uint16_t *src = small + sourceY * sourceWidth;
    for (int x = 0; x < 240; x++) {
      const int sourceX = x * sourceWidth / 240;
      outRows[x] = src[sourceX];
    }
    tft.writePixels(outRows, 240, true, true);
  }
  tft.endWrite();
}

void setup() {
  Serial.begin(115200);
  pinMode(TFT_BLK, OUTPUT);
  digitalWrite(TFT_BLK, HIGH);
  tft.init(240, 280);
  tft.setRotation(0);
  tft.setSPISpeed(SPI_HZ);

  lightPalette[COLOR_BG] = tft.color565(245, 243, 238);
  lightPalette[COLOR_THIN_ROAD] = tft.color565(185, 185, 185);
  lightPalette[COLOR_BOLD_ROAD] = tft.color565(140, 140, 145);
  lightPalette[COLOR_ROUTE] = tft.color565(20, 100, 240);
  lightPalette[COLOR_TEXT] = tft.color565(40, 40, 40);
  lightPalette[COLOR_DESTINATION] = tft.color565(230, 50, 50);
  lightPalette[COLOR_WHITE] = ST77XX_WHITE;
  lightPalette[COLOR_TRAVELLED] = tft.color565(66, 76, 88);
  darkPalette[COLOR_BG] = tft.color565(18, 22, 30);
  darkPalette[COLOR_THIN_ROAD] = tft.color565(78, 84, 96);
  darkPalette[COLOR_BOLD_ROAD] = tft.color565(132, 140, 153);
  darkPalette[COLOR_ROUTE] = tft.color565(45, 135, 255);
  darkPalette[COLOR_TEXT] = tft.color565(232, 235, 240);
  darkPalette[COLOR_DESTINATION] = tft.color565(245, 75, 75);
  darkPalette[COLOR_WHITE] = ST77XX_WHITE;
  darkPalette[COLOR_TRAVELLED] = tft.color565(108, 118, 132);
  lightTheme = {COLOR_BG, COLOR_THIN_ROAD, COLOR_BOLD_ROAD,
                COLOR_ROUTE, COLOR_TEXT, "LIGHT"};
  darkTheme = {COLOR_BG, COLOR_THIN_ROAD, COLOR_BOLD_ROAD,
               COLOR_ROUTE, COLOR_TEXT, "DARK"};
  setDisplayTheme(false);

  Serial.printf("FW: fast-raster vector v8, free heap=%u\n",
                (unsigned)ESP.getFreeHeap());

  if (!allocateBuffers()) {
    Serial.println("buffer allocation failed");
    while (true) delay(1000);
  }
  logHeap("buffers ready:");

  freeQ = xQueueCreate(2, sizeof(uint8_t));
  readyQ = xQueueCreate(1, sizeof(Frame));
  ackQ = xQueueCreate(4, sizeof(uint32_t));
  renderMutex = xSemaphoreCreateMutex();
  if (renderMutex == nullptr) {
    Serial.println("render mutex allocation failed");
    while (true) delay(1000);
  }
  for (uint8_t i = 0; i < 2; i++) xQueueSend(freeQ, &i, 0);
  renderTask = xTaskGetCurrentTaskHandle();   // setup() and loop() use the same task.

  prefs.begin("navwifi", false);
  ssid = prefs.getString("ssid", "");
  password = prefs.getString("password", "");
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t) {
    if (e == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) wifiDropped = true;
  });
  if (ssid.isEmpty()) startPortal();
  else startStation();
  offlineSince = millis();

  xTaskCreatePinnedToCore(networkTask, "net", 8192, nullptr, 2, nullptr, 0);
}

void loop() {
  static uint32_t lastActivity = millis();
  static bool asleep = false;
  static uint32_t lastFrameUs = 0;

  // Wake on new work or sleep until the next vector frame is due.
  uint32_t waitMs = 20;
  if (renderMode == VECTOR_MODE && (vectorDirty || motion.active)) {
    const uint32_t since = micros() - lastFrameUs;
    waitMs = since >= FRAME_US ? 0 : (FRAME_US - since + 999) / 1000;
  }
  if (waitMs) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(waitMs));

  if (statusDirty) {
    statusDirty = false;
    tft.fillScreen(ST77XX_BLACK);
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(60, 130);
    tft.print(statusText);
    lastActivity = millis();
    asleep = false;
    digitalWrite(TFT_BLK, HIGH);
  }

  Frame f;
  if (xQueueReceive(readyQ, &f, 0)) {
    xQueueSend(ackQ, &f.id, 0);       // Allow the sender to prepare the next frame.
    xSemaphoreTake(renderMutex, portMAX_DELAY);
    const uint32_t t0 = millis();
    bool ok = false;
    if (renderMode == IMAGE_MODE && f.generation == generation &&
        jpeg.openRAM(jpegBuf[f.index], f.length, onBlock)) {
      jpeg.setPixelType(RGB565_BIG_ENDIAN);
      ok = jpeg.getWidth() == sourceWidth && jpeg.getHeight() == sourceHeight &&
           jpeg.decode(0, 0, 0);
      jpeg.close();
    }
    const uint32_t t1 = millis();
    if (ok && f.generation == generation) {
      present();
      lastActivity = millis();
      asleep = false;
      digitalWrite(TFT_BLK, HIGH);
      static uint32_t previous = 0;
      Serial.printf("gap=%lu decode=%lu push=%lu bytes=%u\n",
                    millis() - previous, t1 - t0, millis() - t1, (unsigned)f.length);
      previous = millis();
    }
    xSemaphoreGive(renderMutex);
    xQueueSend(freeQ, &f.index, 0);
  }

  if (renderMode == VECTOR_MODE && (vectorDirty || motion.active) &&
      micros() - lastFrameUs >= FRAME_US) {
    const uint32_t frameStart = micros();
    if (renderVectorMap()) {
      lastFrameUs = frameStart;
      lastActivity = millis();
      asleep = false;
      digitalWrite(TFT_BLK, HIGH);
    }
  }

  if (!asleep && millis() - lastActivity >= 60000) {
    asleep = true;
    digitalWrite(TFT_BLK, LOW);
  }
}
