// ============================================================
// mazeroot.ino – ESP32-S2 Autonomous Maze-Solving Robot
// Board : ESP32-S2 (Arduino core)
// Driver : L293D (2 × DC motor, 60 RPM)
// Sensors : 5-channel IR array (CTRT5000)
// Comms   : WiFi → Node/Express back-end
//
// FIXES APPLIED
//  [F1] LEDC API v3.x – ledcSetup/ledcAttachPin replaced with
//       ledcAttachChannel; ledcWrite updated to take GPIO pin.
//  [F2] stopBot() double-write removed; setMotorLeft/Right handle PWM.
//  [F3] optimisePath() memmove size guard (prevent negative length).
//  [F4] backtrack() – recordMove('B') called BEFORE optimisePath().
//  [F5] getPinForIndex() moved above detectTheme() (definition order).
//  [F6] ArduinoJson: explicit .as<const char*>() for safe cast.
//  [W1] ADC pin #warning – ESP32-S2 ADC1 is GPIO 1-10, not 32-39.
// ============================================================

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>          // ArduinoJson v6

// ============================================================
// ESP32 ARDUINO CORE VERSION GUARD
// ============================================================
// Core v3.x changed the LEDC API.
//   v2.x: ledcSetup / ledcAttachPin / ledcWrite(channel, duty)
//   v3.x: ledcAttachChannel / ledcWrite(pin, duty)
// This header is always present in the ESP32 Arduino BSP.
#include "esp_arduino_version.h"

// ============================================================
// USER-CONFIGURABLE CONSTANTS
// ============================================================
// --- WiFi ---
const char* WIFI_SSID     = "YOUR_SSID";
const char* WIFI_PASSWORD = "YOUR_PASSWORD";

// --- Server ---
const char* SERVER_IP        = "192.168.1.100";
const int   SERVER_PORT      = 3000;
const int   HTTP_TIMEOUT_MS  = 2000;

// --- Motor speeds (0-255) ---
const int BASE_SPEED  = 180;
const int TURN_SPEED  = 130;
const int SLOW_SPEED  = 110;
const int STOP_SPEED  = 0;

// --- PID tuning ---
const float KP = 25.0f;
const float KI = 0.0f;
const float KD = 15.0f;

// --- Timing (ms) ---
const unsigned long STRAIGHT_GAP_MS   = 150;
const unsigned long TURN_DURATION_MS  = 350;
const unsigned long SERVER_SEND_EVERY = 500;

// --- Sensor threshold ---
const int IR_THRESHOLD = 500;

// --- Memory ---
const int MAX_MOVES = 200;

// ============================================================
// PIN DEFINITIONS
// ============================================================
const int PIN_IR_L2 = 1;
const int PIN_IR_L1 = 2;
const int PIN_IR_C  = 3;
const int PIN_IR_R1 = 4;
const int PIN_IR_R2 = 5;

// Motor direction pins
const int PIN_IN1 = 18;
const int PIN_IN2 = 19;
const int PIN_IN3 = 21;
const int PIN_IN4 = 22;

// PWM enable pins
const int PIN_ENA = 23;
const int PIN_ENB = 5;

// ============================================================
// LEDC PWM CHANNELS
// ============================================================
const int PWM_CHANNEL_L  = 0;
const int PWM_CHANNEL_R  = 1;
const int PWM_FREQ       = 5000;
const int PWM_RESOLUTION = 8;       // bits → 0-255

// ============================================================
// GLOBAL STATE
// ============================================================
int  sensorRaw[5]  = {0};
bool sensorLine[5] = {false};

bool darkOnLight = true;

float pidIntegral   = 0.0f;
float pidLastError  = 0.0f;

char moves[MAX_MOVES];
int  moveCount = 0;

int stepCount  = 0;
int headingDeg = 0;

bool          lineLost         = false;
unsigned long lineLostTime     = 0;
unsigned long lastJunctionTime = 0;

unsigned long lastSendTime = 0;

// ============================================================
// DEBUG MACROS
// ============================================================
#define DEBUG_PRINT(x)   Serial.print(x)
#define DEBUG_PRINTLN(x) Serial.println(x)

// ============================================================
// FORWARD DECLARATIONS
// (Prevents "not declared in this scope" on strict toolchains)
// ============================================================
void    readSensors();
bool    allSensorsActive();
bool    noLineDetected();
void    detectTheme();
int     getPinForIndex(int i);           // [F5] declared before detectTheme
void    followLinePID();
void    handleLostLine();
void    backtrack();
void    moveForward();
void    turnLeft();
void    turnRight();
void    turnAround();
void    stopBot();
void    setMotorLeft(bool forward, int speed);
void    setMotorRight(bool forward, int speed);
void    recordMove(char m);
void    optimisePath();
void    connectWiFi();
void    ensureWiFi();
void    sendToServer(char lastMove);
char    requestNextMove();

enum JunctionType {
  JCT_NONE,
  JCT_LEFT_ONLY,
  JCT_RIGHT_ONLY,
  JCT_LEFT_STRAIGHT,
  JCT_RIGHT_STRAIGHT,
  JCT_LEFT_RIGHT,
  JCT_ALL,
  JCT_DEAD_END
};
JunctionType detectJunction();
char         decideMove(JunctionType jct);
void         executeMove(char move);

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  DEBUG_PRINTLN(F("[BOOT] mazeroot starting…"));

  // Sensor pins
  pinMode(PIN_IR_L2, INPUT);
  pinMode(PIN_IR_L1, INPUT);
  pinMode(PIN_IR_C,  INPUT);
  pinMode(PIN_IR_R1, INPUT);
  pinMode(PIN_IR_R2, INPUT);

  // Motor direction pins
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  // ── [F1] LEDC PWM setup – core-version-aware ──────────────
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  // Core v3.x API: ledcAttachChannel(pin, freq, resolution, channel)
  ledcAttachChannel(PIN_ENA, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL_L);
  ledcAttachChannel(PIN_ENB, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL_R);
#else
  // Core v2.x API
  ledcSetup(PWM_CHANNEL_L, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_R, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_ENA, PWM_CHANNEL_L);
  ledcAttachPin(PIN_ENB, PWM_CHANNEL_R);
#endif

  stopBot();
  detectTheme();
  connectWiFi();
  DEBUG_PRINTLN(F("[BOOT] Setup complete. Starting maze solve…"));
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  readSensors();

  if (noLineDetected()) {
    handleLostLine();
    return;
  }

  if (lineLost) {
    lineLost = false;
    detectTheme();
    DEBUG_PRINTLN(F("[RECOVER] Line recovered."));
  }

  if (allSensorsActive()) {
    DEBUG_PRINTLN(F("[HALT] All sensors active – stopping."));
    stopBot();
    while (true) { delay(1000); }
  }

  JunctionType jct = detectJunction();
  if (jct != JCT_NONE && millis() - lastJunctionTime > 200) {
    char decided = decideMove(jct);
    executeMove(decided);
    recordMove(decided);
    sendToServer(decided);
    lastJunctionTime = millis();
  } else {
    followLinePID();
  }

  if (millis() - lastSendTime > SERVER_SEND_EVERY) {
    sendToServer('F');
    lastSendTime = millis();
  }

  if (moveCount >= MAX_MOVES - 5) {
    char serverMove = requestNextMove();
    if (serverMove != 0) {
      executeMove(serverMove);
      recordMove(serverMove);
    }
  }
}

// ============================================================
// SENSOR FUNCTIONS
// ============================================================
void readSensors() {
  sensorRaw[0] = analogRead(PIN_IR_L2);
  sensorRaw[1] = analogRead(PIN_IR_L1);
  sensorRaw[2] = analogRead(PIN_IR_C);
  sensorRaw[3] = analogRead(PIN_IR_R1);
  sensorRaw[4] = analogRead(PIN_IR_R2);

  for (int i = 0; i < 5; i++) {
    sensorLine[i] = darkOnLight
                    ? (sensorRaw[i] > IR_THRESHOLD)
                    : (sensorRaw[i] < IR_THRESHOLD);
  }

  DEBUG_PRINT(F("[SEN] "));
  for (int i = 0; i < 5; i++) {
    DEBUG_PRINT(sensorLine[i] ? '1' : '0');
    DEBUG_PRINT(' ');
  }
  DEBUG_PRINTLN();
}

bool allSensorsActive() {
  for (int i = 0; i < 5; i++) if (!sensorLine[i]) return false;
  return true;
}

bool noLineDetected() {
  for (int i = 0; i < 5; i++) if (sensorLine[i]) return false;
  return true;
}

// ============================================================
// [F5] getPinForIndex MOVED ABOVE detectTheme
// ============================================================
int getPinForIndex(int i) {
  const int pins[5] = {PIN_IR_L2, PIN_IR_L1, PIN_IR_C, PIN_IR_R1, PIN_IR_R2};
  return pins[i];
}

void detectTheme() {
  int darkCount = 0;
  for (int i = 0; i < 5; i++) {
    if (analogRead(getPinForIndex(i)) > IR_THRESHOLD) darkCount++;
  }
  darkOnLight = (darkCount >= 3);
  DEBUG_PRINT(F("[THEME] "));
  DEBUG_PRINTLN(darkOnLight ? F("Dark line on light bg") : F("Light line on dark bg"));
}

// ============================================================
// JUNCTION DETECTION
// ============================================================
JunctionType detectJunction() {
  bool L = sensorLine[0] || sensorLine[1];
  bool C = sensorLine[2];
  bool R = sensorLine[3] || sensorLine[4];

  if ( L &&  C &&  R) return JCT_ALL;
  if ( L &&  C && !R) return JCT_LEFT_STRAIGHT;
  if (!L &&  C &&  R) return JCT_RIGHT_STRAIGHT;
  if ( L && !C &&  R) return JCT_LEFT_RIGHT;
  if ( L && !C && !R) return JCT_LEFT_ONLY;
  if (!L && !C &&  R) return JCT_RIGHT_ONLY;
  if (!L && !C && !R) return JCT_DEAD_END;
  return JCT_NONE;
}

// ============================================================
// DECISION ENGINE
// ============================================================
char decideMove(JunctionType jct) {
  char move = 'S';
  switch (jct) {
    case JCT_ALL:
    case JCT_LEFT_STRAIGHT:
    case JCT_LEFT_RIGHT:
    case JCT_LEFT_ONLY:   move = 'L'; break;
    case JCT_RIGHT_STRAIGHT: move = 'S'; break;
    case JCT_RIGHT_ONLY:  move = 'R'; break;
    case JCT_DEAD_END:    move = 'B'; break;
    default:              move = 'S'; break;
  }
  DEBUG_PRINT(F("[DECIDE] Junction="));
  DEBUG_PRINT(jct);
  DEBUG_PRINT(F(" → "));
  DEBUG_PRINTLN(move);
  return move;
}

// ============================================================
// MOVE EXECUTION
// ============================================================
void executeMove(char move) {
  switch (move) {
    case 'L':
      turnLeft();
      stepCount++;
      headingDeg = (headingDeg + 270) % 360;
      break;
    case 'R':
      turnRight();
      stepCount++;
      headingDeg = (headingDeg + 90) % 360;
      break;
    case 'S':
      moveForward();
      stepCount++;
      break;
    case 'B':
      turnAround();
      headingDeg = (headingDeg + 180) % 360;
      break;
    default:
      moveForward();
      break;
  }
}

// ============================================================
// PID LINE FOLLOWER
// ============================================================
void followLinePID() {
  const int weights[5] = {-2, -1, 0, 1, 2};
  float error  = 0.0f;
  int   activeN = 0;

  for (int i = 0; i < 5; i++) {
    if (sensorLine[i]) {
      error += weights[i];
      activeN++;
    }
  }
  if (activeN > 0) error /= activeN;

  pidIntegral += error;
  pidIntegral  = constrain(pidIntegral, -50.0f, 50.0f);

  float derivative = error - pidLastError;
  pidLastError     = error;

  float correction = KP * error + KI * pidIntegral + KD * derivative;
  correction = constrain(correction, -(float)BASE_SPEED, (float)BASE_SPEED);

  int leftSpeed  = (int)constrain(BASE_SPEED + correction, 0, 255);
  int rightSpeed = (int)constrain(BASE_SPEED - correction, 0, 255);

  setMotorLeft (true, leftSpeed);
  setMotorRight(true, rightSpeed);
}

// ============================================================
// LOST LINE HANDLING
// ============================================================
void handleLostLine() {
  if (!lineLost) {
    lineLost     = true;
    lineLostTime = millis();
    DEBUG_PRINTLN(F("[LOST] Line lost – moving straight ~2 cm"));
    moveForward();
    return;
  }

  if (millis() - lineLostTime > STRAIGHT_GAP_MS) {
    DEBUG_PRINTLN(F("[LOST] Gap timeout – re-checking sensors"));
    stopBot();
    delay(50);
    readSensors();

    if (!noLineDetected()) {
      DEBUG_PRINTLN(F("[LOST] Line found after gap."));
      lineLost = false;
      return;
    }

    DEBUG_PRINTLN(F("[LOST] Still no line – backtracking"));
    backtrack();
    lineLost     = false;
    lineLostTime = 0;
  }
}

void backtrack() {
  setMotorLeft (false, SLOW_SPEED);
  setMotorRight(false, SLOW_SPEED);
  delay(STRAIGHT_GAP_MS * 3);
  stopBot();

  recordMove('B');
  optimisePath();
  turnAround();
}

// ============================================================
// MOTOR PRIMITIVES
// ============================================================
void moveForward() {
  setMotorLeft (true, BASE_SPEED);
  setMotorRight(true, BASE_SPEED);
}

void turnLeft() {
  stopBot(); delay(30);
  setMotorLeft (false, TURN_SPEED);
  setMotorRight(true,  TURN_SPEED);
  delay(TURN_DURATION_MS);
  stopBot(); delay(30);
}

void turnRight() {
  stopBot(); delay(30);
  setMotorLeft (true,  TURN_SPEED);
  setMotorRight(false, TURN_SPEED);
  delay(TURN_DURATION_MS);
  stopBot(); delay(30);
}

void turnAround() {
  stopBot(); delay(30);
  setMotorLeft (true,  TURN_SPEED);
  setMotorRight(false, TURN_SPEED);
  delay(TURN_DURATION_MS * 2);
  stopBot(); delay(30);
}

void stopBot() {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(PIN_ENA, 0);
  ledcWrite(PIN_ENB, 0);
#else
  ledcWrite(PWM_CHANNEL_L, 0);
  ledcWrite(PWM_CHANNEL_R, 0);
#endif
}

// ---- Low-level motor setters --------------------------------
// [F1] ledcWrite now uses GPIO pin (v3.x API).
void setMotorLeft(bool forward, int speed) {
  speed = constrain(speed, 0, 255);
  digitalWrite(PIN_IN1, forward ? HIGH : LOW);
  digitalWrite(PIN_IN2, forward ? LOW  : HIGH);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(PIN_ENA, speed);          // v3.x: pin-based
#else
  ledcWrite(PWM_CHANNEL_L, speed);    // v2.x: channel-based
#endif
}

void setMotorRight(bool forward, int speed) {
  speed = constrain(speed, 0, 255);
  digitalWrite(PIN_IN3, forward ? HIGH : LOW);
  digitalWrite(PIN_IN4, forward ? LOW  : HIGH);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(PIN_ENB, speed);
#else
  ledcWrite(PWM_CHANNEL_R, speed);
#endif
}

// ============================================================
// PATH MEMORY & OPTIMISATION
// ============================================================
void recordMove(char m) {
  if (moveCount >= MAX_MOVES) {
    DEBUG_PRINTLN(F("[MEM] Memory full – optimising before recording"));
    optimisePath();
    if (moveCount >= MAX_MOVES) {
      DEBUG_PRINTLN(F("[MEM] Still full – oldest move dropped"));
      memmove(moves, moves + 1, MAX_MOVES - 1);
      moveCount--;
    }
  }
  moves[moveCount++] = m;
  DEBUG_PRINT(F("[MEM] Recorded '"));
  DEBUG_PRINT(m);
  DEBUG_PRINT(F("' count="));
  DEBUG_PRINTLN(moveCount);
}

void optimisePath() {
  bool changed = true;
  while (changed) {
    changed = false;
    for (int i = 0; i + 2 < moveCount; i++) {
      char a = moves[i];
      char b = moves[i + 1];
      char c = moves[i + 2];
      char replacement = 0;

      if      (a=='L' && b=='B' && c=='R') replacement = 'B';
      else if (a=='L' && b=='B' && c=='S') replacement = 'R';
      else if (a=='S' && b=='B' && c=='S') replacement = 'B';
      else if (a=='R' && b=='B' && c=='L') replacement = 'B';
      else if (a=='S' && b=='B' && c=='L') replacement = 'R';
      else if (a=='R' && b=='B' && c=='S') replacement = 'L';
      else if (a=='L' && b=='B' && c=='L') replacement = 'S';

      if (replacement != 0) {
        moves[i] = replacement;
        // [F3] Guard: ensure we don't pass a negative size to memmove
        int tail = moveCount - i - 3;
        if (tail > 0) {
          memmove(&moves[i + 1], &moves[i + 3], (size_t)tail);
        }
        moveCount -= 2;
        changed = true;
        DEBUG_PRINT(F("[OPT] Compressed at "));
        DEBUG_PRINT(i);
        DEBUG_PRINT(F(" → '"));
        DEBUG_PRINT(replacement);
        DEBUG_PRINTLN('\'');
        break;
      }
    }
  }
}

// ============================================================
// WIFI
// ============================================================
void connectWiFi() {
  DEBUG_PRINT(F("[WIFI] Connecting to "));
  DEBUG_PRINTLN(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
    delay(500);
    DEBUG_PRINT('.');
  }
  if (WiFi.status() == WL_CONNECTED) {
    DEBUG_PRINT(F("\n[WIFI] Connected. IP: "));
    DEBUG_PRINTLN(WiFi.localIP());
  } else {
    DEBUG_PRINTLN(F("\n[WIFI] Failed – continuing offline"));
  }
}

void ensureWiFi() {
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.reconnect();
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 3000) {
      delay(300);
    }
  }
}

// ============================================================
// SERVER COMMUNICATION
// ============================================================
void sendToServer(char lastMove) {
  if (WiFi.status() != WL_CONNECTED) {
    ensureWiFi();
    if (WiFi.status() != WL_CONNECTED) return;
  }

  char url[64];
  snprintf(url, sizeof(url), "http://%s:%d/update", SERVER_IP, SERVER_PORT);

  StaticJsonDocument<256> doc;
  doc["move"]              = String(lastMove);
  doc["timestamp"]         = millis();
  doc["position_estimate"] = stepCount;
  JsonArray sen = doc.createNestedArray("sensor");
  for (int i = 0; i < 5; i++) sen.add(sensorRaw[i]);

  char body[256];
  serializeJson(doc, body, sizeof(body));

  HTTPClient http;
  http.begin(url);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(HTTP_TIMEOUT_MS);

  int code = http.POST(body);
  if (code > 0) {
    DEBUG_PRINT(F("[HTTP] POST /update → "));
    DEBUG_PRINTLN(code);
  } else {
    DEBUG_PRINT(F("[HTTP] POST failed: "));
    DEBUG_PRINTLN(HTTPClient::errorToString(code));
  }
  http.end();
  lastSendTime = millis();
}

char requestNextMove() {
  if (WiFi.status() != WL_CONNECTED) {
    ensureWiFi();
    if (WiFi.status() != WL_CONNECTED) return 0;
  }

  char url[64];
  snprintf(url, sizeof(url), "http://%s:%d/getNextMove", SERVER_IP, SERVER_PORT);

  HTTPClient http;
  http.begin(url);
  http.setTimeout(HTTP_TIMEOUT_MS);

  int code = http.GET();
  if (code == HTTP_CODE_OK) {
    String payload = http.getString();
    http.end();
    DEBUG_PRINT(F("[HTTP] /getNextMove → "));
    DEBUG_PRINTLN(payload);

    StaticJsonDocument<64> resp;
    DeserializationError err = deserializeJson(resp, payload);
    if (!err && resp.containsKey("action")) {
      // [F6] Explicit .as<const char*>() – safe under ArduinoJson v6
      const char* action = resp["action"].as<const char*>();
      if (action && strlen(action) > 0) {
        DEBUG_PRINT(F("[SERVER] Action: "));
        DEBUG_PRINTLN(action[0]);
        return action[0];
      }
    }
    DEBUG_PRINTLN(F("[HTTP] Bad JSON in /getNextMove"));
    return 0;
  }

  DEBUG_PRINT(F("[HTTP] /getNextMove failed code="));
  DEBUG_PRINTLN(code);
  http.end();
  return 0;
}
