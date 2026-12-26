#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <math.h>
#include <stdio.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

#define TFT_CS   5
#define TFT_DC   16
#define TFT_RST  17
#define TFT_BLK  4

Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);

struct Theme {
  uint16_t bg, thinRoad, boldRoad, route, text;
  const char *name;
};
Theme lightTheme;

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
  int16_t carY;
  float originX;
  float originY;
  float headingDegrees;

  void project(const MapPoint &point, int16_t &screenX, int16_t &screenY) const {
    const float east = point.x - originX;
    const float north = point.y - originY;
    const float radians = headingDegrees * PI / 180.0f;
    // Rotate the map by -heading in compass space. The car's forward bearing
    // therefore remains straight up while the road geometry turns underneath.
    const float eastOnScreen = east * cosf(radians) - north * sinf(radians);
    const float northOnScreen = east * sinf(radians) + north * cosf(radians);
    screenX = centerX + lroundf(eastOnScreen / metersPerPixel);
    screenY = carY - lroundf(northOnScreen / metersPerPixel);
  }
};

MapViewport viewport = {1.25f, 120, 196, 0.0f, 0.0f, 0.0f};
float carMapX = 0.0f;
float carMapY = 0.0f;
float carHeadingDegrees = 0.0f;

const uint8_t MAX_ROADS = 24;
const uint8_t MAX_ROAD_POINTS = 24;
const uint8_t MAX_ROUTE_POINTS = 64;
struct RoadLine {
  uint8_t roadClass;
  uint8_t count;
  MapPoint points[MAX_ROAD_POINTS];
};
RoadLine receivedRoads[MAX_ROADS];
MapPoint receivedRoute[MAX_ROUTE_POINTS];
uint8_t receivedRoadCount = 0;
uint8_t receivedRouteCount = 0;
bool receivingMap = false;
bool receivedMapComplete = false;
struct LineInput {
  char buffer[384];
  size_t length = 0;
  bool overflow = false;
};
LineInput serialInput;
LineInput networkInput;
bool replyOverTcp = false;
bool positionDirty = false;

WebServer setupServer(3333);
Preferences preferences;
WiFiClient phoneClient;
String savedSsid;
String savedPassword;
bool portalActive = false;
bool stationWasConnected = false;
bool tcpWasConnected = false;
uint32_t wifiStartedAt = 0;
uint32_t lastTcpAttemptAt = 0;

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    Serial.printf("Wi-Fi event: station disconnected, reason=%u\n",
                  info.wifi_sta_disconnected.reason);
  } else if (event == ARDUINO_EVENT_WIFI_STA_CONNECTED) {
    Serial.println("Wi-Fi event: station associated with hotspot");
  } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    Serial.print("Wi-Fi event: got IP ");
    Serial.println(WiFi.localIP());
  }
}

// Draw map geometry into either the full display or a small car repaint patch.
void thickPath(Adafruit_GFX &surface, const MapPoint *points, int count,
               int width, uint16_t color, int16_t offsetX = 0, int16_t offsetY = 0) {
  const float radius = width / 2.0f;
  for (int i = 0; i < count - 1; i++) {
    int16_t x0, y0, x1, y1;
    viewport.project(points[i], x0, y0);
    viewport.project(points[i + 1], x1, y1);
    x0 -= offsetX; y0 -= offsetY;
    x1 -= offsetX; y1 -= offsetY;

    const float dx = x1 - x0, dy = y1 - y0;
    const float length = sqrtf(dx * dx + dy * dy);
    if (length == 0) continue;
    const int ox = lroundf(-dy / length * radius);
    const int oy = lroundf(dx / length * radius);
    surface.fillTriangle(x0 + ox, y0 + oy, x0 - ox, y0 - oy,
                         x1 + ox, y1 + oy, color);
    surface.fillTriangle(x0 - ox, y0 - oy, x1 - ox, y1 - oy,
                         x1 + ox, y1 + oy, color);
    surface.fillCircle(x0, y0, width / 2, color);
    surface.fillCircle(x1, y1, width / 2, color);
  }
}

void drawRoadLayer(Adafruit_GFX &surface, int16_t offsetX = 0, int16_t offsetY = 0) {
  for (uint8_t i = 0; i < receivedRoadCount; i++) {
    const RoadLine &road = receivedRoads[i];
    const bool major = road.roadClass == 2;
    thickPath(surface, road.points, road.count, major ? BOLD_W : THIN_W,
              major ? lightTheme.boldRoad : lightTheme.thinRoad, offsetX, offsetY);
  }
  if (receivedRouteCount >= 2) {
    thickPath(surface, receivedRoute, receivedRouteCount, ROUTE_W,
              lightTheme.route, offsetX, offsetY);
  }
}

void drawDestination(Adafruit_GFX &surface, int16_t offsetX = 0, int16_t offsetY = 0) {
  const MapPoint *destination = nullptr;
  if (receivedRouteCount > 0) {
    destination = &receivedRoute[receivedRouteCount - 1];
  }
  if (destination == nullptr) return;

  int16_t x, y;
  viewport.project(*destination, x, y);
  x -= offsetX; y -= offsetY;
  if (x < -12 || x >= surface.width() + 12 || y < 18 || y >= surface.height() + 12) return;
  const uint16_t red = tft.color565(230, 50, 50);
  surface.fillTriangle(x - 9, y - 4, x + 9, y - 4, x, y + 11, red);
  surface.fillCircle(x, y - 8, 10, red);
  surface.fillCircle(x, y - 8, 4, ST77XX_WHITE);
}

void drawCar(Adafruit_GFX &surface, int16_t x, int16_t y, float headingDegrees) {
  (void)headingDegrees;
  surface.fillCircle(x, y, 13, ST77XX_WHITE);
  surface.fillCircle(x, y, 10, lightTheme.route);
  surface.fillTriangle(x, y - 13, x - 7, y + 7, x + 7, y + 7, ST77XX_WHITE);
}

void drawWaitStatus(const char *message) {
  tft.fillScreen(lightTheme.bg);
  tft.setTextSize(2);
  tft.setTextColor(lightTheme.text, lightTheme.bg);
  tft.setCursor(42, 130);
  tft.print(message);
}

void drawMap(const Theme &theme) {
  if (!receivingMap || !receivedMapComplete || receivedRouteCount < 2) {
    drawWaitStatus(tcpWasConnected ? "WAIT ROUTE" : "WAIT PHONE");
    return;
  }

  Adafruit_GFX &surface = tft;
  Serial.println("MAP draw: clearing TFT");
  surface.fillScreen(theme.bg);
  Serial.println("MAP draw: road and route geometry");
  drawRoadLayer(surface);
  Serial.println("MAP draw: destination and vehicle");
  drawDestination(surface);
  drawCar(surface, viewport.centerX, viewport.carY, carHeadingDegrees);

  surface.setTextSize(2);
  surface.setTextColor(theme.text, theme.bg);
  surface.setCursor(14, 14);
  surface.print("LIGHT");
  surface.setCursor(142, 14);
  surface.print("HDG ");
  int heading = ((int)lroundf(carHeadingDegrees) % 360 + 360) % 360;
  if (heading < 100) surface.print('0');
  if (heading < 10) surface.print('0');
  surface.print(heading);
  Serial.println("MAP draw: complete");
}

void renderCarPosition() {
  viewport.originX = carMapX;
  viewport.originY = carMapY;
  viewport.headingDegrees = carHeadingDegrees;
  drawMap(lightTheme);
}

// USB serial protocol (one newline-terminated message per line):
// M                 start a fresh map snapshot
// R,class,x,y,...   add one road (class 2 major, class 1 minor)
// N,x,y,...         append route points
// P,x,y,heading     set car position in local metres and heading in degrees
// E                 finish the snapshot and draw it
// W,RESET           erase saved Wi-Fi credentials and restart setup AP

bool parseFloatToken(char *token, float &value) {
  if (token == nullptr || *token == '\0') return false;
  char *end = nullptr;
  value = strtof(token, &end);
  return end != token && *end == '\0' && isfinite(value) && fabsf(value) <= 100000.0f;
}

bool parseGeometry(char *line, MapPoint *points, uint8_t maxPoints,
                   uint8_t &pointCount, bool hasClass, uint8_t &roadClass,
                   uint8_t minPoints = 2) {
  pointCount = 0;
  char *save = nullptr;
  char *token = strtok_r(line, ",", &save);  // command
  if (token == nullptr) return false;

  if (hasClass) {
    token = strtok_r(nullptr, ",", &save);
    if (token == nullptr || (strcmp(token, "1") != 0 && strcmp(token, "2") != 0)) {
      return false;
    }
    roadClass = (uint8_t)(token[0] - '0');
  }

  while (true) {
    char *xToken = strtok_r(nullptr, ",", &save);
    if (xToken == nullptr) break;
    char *yToken = strtok_r(nullptr, ",", &save);
    if (yToken == nullptr || pointCount >= maxPoints) return false;
    float x, y;
    if (!parseFloatToken(xToken, x) || !parseFloatToken(yToken, y)) return false;
    points[pointCount++] = {x, y};
  }
  return pointCount >= minPoints;
}

void sendReply(const char *message) {
  if (replyOverTcp && phoneClient.connected()) {
    phoneClient.println(message);
  } else {
    Serial.println(message);
  }
}

void processLine(char *line, bool overTcp) {
  replyOverTcp = overTcp;
  if (strcmp(line, "W,RESET") == 0) {
    sendReply("OK RESET; clearing Wi-Fi and restarting");
    preferences.clear();
    WiFi.disconnect(true, true);
    delay(300);
    ESP.restart();
  } else if (strcmp(line, "M") == 0) {
    receivedRoadCount = 0;
    receivedRouteCount = 0;
    receivingMap = true;
    receivedMapComplete = false;
    viewport.originX = 0;
    viewport.originY = 0;
    Serial.println("RX TCP/USB: M (new map)");
    sendReply("OK M");
  } else if (strncmp(line, "R,", 2) == 0 && receivingMap && !receivedMapComplete) {
    if (receivedRoadCount >= MAX_ROADS) {
      sendReply("ERR: too many roads");
    } else {
      uint8_t count = 0;
      uint8_t roadClass = 0;
      if (!parseGeometry(line, receivedRoads[receivedRoadCount].points,
                         MAX_ROAD_POINTS, count, true, roadClass)) {
        sendReply("ERR: invalid R geometry");
      } else {
        receivedRoads[receivedRoadCount].roadClass = roadClass;
        receivedRoads[receivedRoadCount].count = count;
        receivedRoadCount++;
        if (!overTcp) Serial.println("RX USB: R");
        sendReply("OK R");
      }
    }
  } else if (strncmp(line, "N,", 2) == 0 && receivingMap && !receivedMapComplete) {
    uint8_t count = 0;
    uint8_t ignoredClass = 0;
    if (!parseGeometry(line, receivedRoute + receivedRouteCount,
                         MAX_ROUTE_POINTS - receivedRouteCount, count, false,
                         ignoredClass, receivedRouteCount == 0 ? 2 : 1)) {
      Serial.printf("Route chunk rejected; existing points=%u\n", receivedRouteCount);
      sendReply("ERR: invalid N geometry or route full");
    } else {
      receivedRouteCount += count;
      if (!overTcp) Serial.println("RX USB: N");
      sendReply("OK N");
    }
  } else if (strncmp(line, "P,", 2) == 0) {
    float x, y, heading;
    if (sscanf(line, "P,%f,%f,%f", &x, &y, &heading) == 3 &&
        isfinite(x) && isfinite(y) && isfinite(heading) &&
        fabsf(x) <= 100000.0f && fabsf(y) <= 100000.0f) {
      carMapX = x;
      carMapY = y;
      carHeadingDegrees = fmodf(heading, 360.0f);
      if (carHeadingDegrees < 0) carHeadingDegrees += 360.0f;
      viewport.originX = carMapX;
      viewport.originY = carMapY;
      viewport.headingDegrees = carHeadingDegrees;
      sendReply("OK P");
      if (!receivingMap || receivedMapComplete) {
        if (overTcp) {
          positionDirty = true;
        } else {
          renderCarPosition();
        }
      }
    } else {
      sendReply("ERR: use P,x,y,heading");
    }
  } else if (strcmp(line, "E") == 0 && receivingMap && !receivedMapComplete) {
    Serial.printf("MAP E accepted: routePoints=%u roads=%u\n",
                  receivedRouteCount, receivedRoadCount);
    receivedMapComplete = true;
    drawMap(lightTheme);
    Serial.printf("MAP ready: roads=%u routePoints=%u\n",
                  receivedRoadCount, receivedRouteCount);
    sendReply("OK E");
  } else if (strcmp(line, "E") == 0) {
    Serial.printf("MAP E ignored: receiving=%u complete=%u routePoints=%u\n",
                  receivingMap, receivedMapComplete, receivedRouteCount);
    sendReply("ERR: map E out of sequence");
  } else {
    sendReply("ERR: use M, R, N, P or E");
  }
  replyOverTcp = false;
}

void feedLineInput(LineInput &input, char value, bool overTcp) {
  if (value == '\r') return;
  if (value != '\n') {
    if (!overTcp) Serial.write(value);
    if (input.length < sizeof(input.buffer) - 1) {
      input.buffer[input.length++] = value;
    } else {
      input.overflow = true;
    }
    return;
  }

  if (!overTcp) Serial.println();
  if (input.overflow) {
    replyOverTcp = overTcp;
    sendReply("ERR: line too long");
    replyOverTcp = false;
  } else {
    input.buffer[input.length] = '\0';
    if (overTcp && strcmp(input.buffer, "P") != 0 &&
        strncmp(input.buffer, "P,", 2) != 0) {
      Serial.print("RX TCP: ");
      Serial.println(input.buffer);
    }
    processLine(input.buffer, overTcp);
  }
  input.length = 0;
  input.overflow = false;
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    feedLineInput(serialInput, (char)Serial.read(), false);
  }
}

void startProvisioningPortal(bool withStation) {
  WiFi.mode(withStation ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP("NavSetup");
  portalActive = true;
  setupServer.on("/", HTTP_GET, []() {
    setupServer.send(200, "text/html",
      "<html><body><h3>NavSetup</h3><form method='post' action='/wifi'>"
      "<label>Hotspot SSID <input name='ssid'></label><br>"
      "<label>Password <input name='password' type='password'></label><br>"
      "<button type='submit'>Save and restart</button></form></body></html>");
  });
  setupServer.on("/wifi", HTTP_POST, []() {
    const String ssid = setupServer.arg("ssid");
    const String password = setupServer.arg("password");
    if (ssid.isEmpty() || ssid.length() > 32 || password.length() > 63) {
      setupServer.send(400, "text/plain", "Invalid SSID or password length");
      return;
    }
    preferences.putString("ssid", ssid);
    preferences.putString("password", password);
    setupServer.send(200, "text/plain", "Saved. Restarting device.");
    delay(300);
    ESP.restart();
  });
  setupServer.on("/reset", HTTP_POST, []() {
    preferences.clear();
    setupServer.send(200, "text/plain", "Wi-Fi settings cleared. Restarting.");
    delay(300);
    ESP.restart();
  });
  setupServer.begin();
  Serial.print("SETUP AP NavSetup at ");
  Serial.println(WiFi.softAPIP());
}

void maintainWifiAndTcp() {
  if (portalActive) setupServer.handleClient();
  const uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (stationWasConnected) {
      phoneClient.stop();
      networkInput.length = 0;
      networkInput.overflow = false;
      stationWasConnected = false;
      tcpWasConnected = false;
      Serial.println("Wi-Fi disconnected");
      drawWaitStatus("WAIT PHONE");
    }
    if (savedSsid.isEmpty()) return;
    // Do not call WiFi.begin() while the ESP32's station attempt is active.
    // Auto-reconnect handles retries; the setup AP is the recovery path.
    if (!portalActive && now - wifiStartedAt >= 120000) {
      startProvisioningPortal(true);
    }
    return;
  }

  if (!stationWasConnected) {
    stationWasConnected = true;
    Serial.print("Wi-Fi connected; device IP ");
    Serial.print(WiFi.localIP());
    Serial.print("; gateway ");
    Serial.println(WiFi.gatewayIP());
  }

  if (portalActive) {
    setupServer.stop();
    WiFi.softAPdisconnect(true);
    portalActive = false;
    WiFi.mode(WIFI_STA);
  }

  if (phoneClient.connected()) {
    if (!tcpWasConnected) {
      tcpWasConnected = true;
      Serial.println("TCP connected to phone");
    }
    while (phoneClient.available() > 0) {
      feedLineInput(networkInput, (char)phoneClient.read(), true);
    }
    return;
  }

  if (tcpWasConnected) {
    tcpWasConnected = false;
    networkInput.length = 0;
    networkInput.overflow = false;
    Serial.println("TCP disconnected");
      drawWaitStatus("WAIT PHONE");
  }

  if (now - lastTcpAttemptAt >= 3000) {
    lastTcpAttemptAt = now;
    const IPAddress serverAddress = WiFi.gatewayIP();
    Serial.print("Connecting to phone server ");
    Serial.println(serverAddress);
    if (phoneClient.connect(serverAddress, 3333)) {
      phoneClient.setNoDelay(true);
      tcpWasConnected = true;
      Serial.println("TCP connected");
      drawWaitStatus("WAIT ROUTE");
      Serial.println("TFT status drawn: WAIT ROUTE");
      phoneClient.println("HELLO,1");
    } else {
      Serial.println("TCP connect failed; retrying");
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("FW: heading-up-fixed-arrow-status-v3");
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

  drawWaitStatus("WAIT PHONE");
  preferences.begin("navwifi", false);
  savedSsid = preferences.getString("ssid", "");
  savedPassword = preferences.getString("password", "");
  if (savedSsid.isEmpty()) {
    startProvisioningPortal(false);
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    // Phone hotspots can drop a sleeping station between navigation updates.
    WiFi.setSleep(false);
    WiFi.onEvent(onWiFiEvent);
    WiFi.begin(savedSsid.c_str(), savedPassword.c_str());
    wifiStartedAt = millis();
    Serial.println("Wi-Fi connecting; setup AP starts after 2 minutes if needed");
  }
  Serial.println("READY: M/R/N/P/E map protocol; W,RESET clears Wi-Fi credentials");
}

void loop() {
  handleSerialInput();
  maintainWifiAndTcp();
  // If TCP accumulated several position messages while rendering, draw only
  // the newest one. This prevents a stale-position backlog from building up.
  if (positionDirty) {
    positionDirty = false;
    renderCarPosition();
  }
}
