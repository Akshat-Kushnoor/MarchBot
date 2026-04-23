// ============================================================
//  mazeroot.ino  –  ESP32-S2 Autonomous Maze-Solving Robot
//  Board   : ESP32-S2 (Arduino core)
//  Driver  : L293D  (2 × DC motor, 60 RPM)
//  Sensors : 5-channel IR array (CTRT5000)
//  Comms   : WiFi  →  Node/Express back-end
// ============================================================

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>          // ArduinoJson v6

// ============================================================
//  USER-CONFIGURABLE CONSTANTS
// ============================================================

// --- WiFi ---
const char* WIFI_SSID     = "YOUR_SSID";
const char* WIFI_PASSWORD = "YOUR_PASSWORD";

// --- Server ---
const char* SERVER_IP     = "192.168.1.100";   // Change to your server IP
const int   SERVER_PORT   = 3000;
const int   HTTP_TIMEOUT_MS = 2000;             // ms before giving up on a request

// --- Motor speeds  (0-255) ---
const int BASE_SPEED      = 180;   // Normal forward speed
const int TURN_SPEED      = 130;   // Speed during a junction turn
const int SLOW_SPEED      = 110;   // Gentle correction speed
const int STOP_SPEED      = 0;

// --- PID tuning ---
const float KP            = 25.0f;
const float KI            = 0.0f;   // Keep 0 unless steady-state drift is observed
const float KD            = 15.0f;

// --- Timing (ms) ---
const unsigned long STRAIGHT_GAP_MS   = 150;   // Time to cross ~2 cm gap at base speed
const unsigned long TURN_DURATION_MS  = 350;   // 90° turn duration (tune per chassis)
const unsigned long SERVER_SEND_EVERY = 500;   // Periodic telemetry interval

// --- Sensor thresholds ---
const int IR_THRESHOLD    = 500;   // Analog value above = line detected (adjust for surface)

// --- Memory ---
const int  MAX_MOVES      = 200;

// ============================================================
//  PIN DEFINITIONS   (change freely)
// ============================================================

// IR sensors (analog-capable GPIO)
const int PIN_IR_L2  = 34;   // Left-most
const int PIN_IR_L1  = 35;
const int PIN_IR_C   = 32;   // Centre
const int PIN_IR_R1  = 33;
const int PIN_IR_R2  = 25;   // Right-most

// Motor driver – direction
const int PIN_IN1    = 18;   // Left motor
const int PIN_IN2    = 19;
const int PIN_IN3    = 21;   // Right motor
const int PIN_IN4    = 22;

// Motor driver – PWM enable
const int PIN_ENA    = 23;  // Left motor speed
const int PIN_ENB    = 5;  // Right motor speed

// ============================================================
//  LEDC PWM CHANNELS (ESP32-S2 uses ledc API)
// ============================================================
const int PWM_CHANNEL_L  = 0;
const int PWM_CHANNEL_R  = 1;
const int PWM_FREQ       = 5000;   // Hz
const int PWM_RESOLUTION = 8;     // bits → 0-255

// ============================================================
//  GLOBAL STATE
// ============================================================

// --- Sensor readings ---
int  sensorRaw[5]   = {0, 0, 0, 0, 0};
bool sensorLine[5]  = {false};   // true = line detected

// --- Theme (which colour is the line?) ---
// true  = dark line on light background
// false = light line on dark background
bool darkOnLight = true;

// --- PID ---
float pidIntegral   = 0.0f;
float pidLastError  = 0.0f;

// --- Path memory ---
char  moves[MAX_MOVES];
int   moveCount     = 0;

// --- Position estimate ---
int   stepCount     = 0;
int   headingDeg    = 0;  // 0=North,90=East,180=South,270=West  (relative)

// --- Lost-line state ---
bool  lineLost      = false;
unsigned long lineLostTime = 0;

// --- Server telemetry ---
unsigned long lastSendTime = 0;

// ============================================================
//  HELPER MACROS
// ============================================================
#define DEBUG_PRINT(x)   Serial.print(x)
#define DEBUG_PRINTLN(x) Serial.println(x)

// ============================================================
//  SETUP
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

  // PWM setup (ledc – ESP32-S2)
  ledcSetup(PWM_CHANNEL_L, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_R, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_ENA, PWM_CHANNEL_L);
  ledcAttachPin(PIN_ENB, PWM_CHANNEL_R);

  stopBot();

  // Detect initial line theme
  detectTheme();

  // Connect WiFi (non-blocking attempt)
  connectWiFi();

  DEBUG_PRINTLN(F("[BOOT] Setup complete. Starting maze solve…"));
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  readSensors();

  // ── Total fill detection (stop condition) ──────────────────
  if (allSensorsActive()) {
    DEBUG_PRINTLN(F("[HALT] All sensors active (full fill) – stopping."));
    stopBot();
    while (true) { delay(1000); }   // Halt permanently
  }

  // ── Lost line handling ─────────────────────────────────────
  if (noLineDetected()) {
    handleLostLine();
    return;
  }

  // If we just recovered from a lost-line state, re-calibrate theme
  if (lineLost) {
    lineLost = false;
    detectTheme();
    DEBUG_PRINTLN(F("[RECOVER] Line recovered."));
  }

  // ── Junction detection & decision ─────────────────────────
  JunctionType jct = detectJunction();

  if (jct != JCT_NONE) {
    char decided = decideMove(jct);
    executeMove(decided);
    recordMove(decided);

    // Telemetry at each decision point
    sendToServer(decided);
  } else {
    // ── PID line following ────────────────────────────────
    followLinePID();
  }

  // ── Periodic telemetry ────────────────────────────────────
  if (millis() - lastSendTime > SERVER_SEND_EVERY) {
    sendToServer('F');   // 'F' = forward / no junction
    lastSendTime = millis();
  }

  // ── Memory-full: ask server ───────────────────────────────
  if (moveCount >= MAX_MOVES - 5) {
    char serverMove = requestNextMove();
    if (serverMove != 0) {
      executeMove(serverMove);
      recordMove(serverMove);
    }
  }
}

// ============================================================
//  SENSOR FUNCTIONS
// ============================================================

void readSensors() {
  sensorRaw[0] = analogRead(PIN_IR_L2);
  sensorRaw[1] = analogRead(PIN_IR_L1);
  sensorRaw[2] = analogRead(PIN_IR_C);
  sensorRaw[3] = analogRead(PIN_IR_R1);
  sensorRaw[4] = analogRead(PIN_IR_R2);

  for (int i = 0; i < 5; i++) {
    // Theme-aware: flip logic if light line on dark bg
    if (darkOnLight) {
      sensorLine[i] = (sensorRaw[i] > IR_THRESHOLD);
    } else {
      sensorLine[i] = (sensorRaw[i] < IR_THRESHOLD);
    }
  }

  DEBUG_PRINT(F("[SEN] "));
  for (int i = 0; i < 5; i++) {
    DEBUG_PRINT(sensorLine[i] ? '1' : '0');
    DEBUG_PRINT(' ');
  }
  DEBUG_PRINTLN();
}

// Returns true when every sensor sees the line colour
bool allSensorsActive() {
  for (int i = 0; i < 5; i++) {
    if (!sensorLine[i]) return false;
  }
  return true;
}

// Returns true when no sensor sees the line colour
bool noLineDetected() {
  for (int i = 0; i < 5; i++) {
    if (sensorLine[i]) return false;
  }
  return true;
}

// ============================================================
//  THEME DETECTION
// ============================================================

void detectTheme() {
  // Sample sensors while stationary
  int darkCount = 0;
  for (int i = 0; i < 5; i++) {
    if (analogRead(getPinForIndex(i)) > IR_THRESHOLD) darkCount++;
  }
  // Majority vote: if most sensors read "high" assume dark-on-light
  darkOnLight = (darkCount >= 3);
  DEBUG_PRINT(F("[THEME] "));
  DEBUG_PRINTLN(darkOnLight ? F("Dark line on light bg") : F("Light line on dark bg"));
}

int getPinForIndex(int i) {
  const int pins[5] = {PIN_IR_L2, PIN_IR_L1, PIN_IR_C, PIN_IR_R1, PIN_IR_R2};
  return pins[i];
}

// ============================================================
//  JUNCTION DETECTION
// ============================================================

enum JunctionType {
  JCT_NONE,
  JCT_LEFT_ONLY,
  JCT_RIGHT_ONLY,
  JCT_LEFT_STRAIGHT,
  JCT_RIGHT_STRAIGHT,
  JCT_LEFT_RIGHT,           // T-junction
  JCT_ALL,                  // cross-roads
  JCT_DEAD_END
};

JunctionType detectJunction() {
  bool L  = sensorLine[0] || sensorLine[1];   // left side active
  bool C  = sensorLine[2];                    // centre active
  bool R  = sensorLine[3] || sensorLine[4];   // right side active

  if (L && C && R)  return JCT_ALL;
  if (L && C && !R) return JCT_LEFT_STRAIGHT;
  if (!L && C && R) return JCT_RIGHT_STRAIGHT;
  if (L && !C && R) return JCT_LEFT_RIGHT;
  if (L && !C && !R) return JCT_LEFT_ONLY;
  if (!L && !C && R) return JCT_RIGHT_ONLY;
  if (!L && !C && !R) return JCT_DEAD_END;

  return JCT_NONE;   // centre only → just follow
}

// ============================================================
//  DECISION ENGINE  (Left > Straight > Right)
// ============================================================

char decideMove(JunctionType jct) {
  char move = 'S';

  switch (jct) {
    case JCT_ALL:
    case JCT_LEFT_STRAIGHT:
    case JCT_LEFT_RIGHT:
    case JCT_LEFT_ONLY:
      move = 'L';
      break;

    case JCT_RIGHT_STRAIGHT:
      move = 'S';
      break;

    case JCT_RIGHT_ONLY:
      move = 'R';
      break;

    case JCT_DEAD_END:
      move = 'B';   // backtrack
      break;

    default:
      move = 'S';
      break;
  }

  DEBUG_PRINT(F("[DECIDE] Junction="));
  DEBUG_PRINT(jct);
  DEBUG_PRINT(F(" → "));
  DEBUG_PRINTLN(move);
  return move;
}

// ============================================================
//  MOVE EXECUTION
// ============================================================

void executeMove(char move) {
  switch (move) {
    case 'L':
      turnLeft();
      stepCount++;
      headingDeg = (headingDeg + 270) % 360;   // -90°
      break;
    case 'R':
      turnRight();
      stepCount++;
      headingDeg = (headingDeg + 90) % 360;    // +90°
      break;
    case 'S':
      moveForward();
      stepCount++;
      break;
    case 'B':
      turnAround();
      break;
    default:
      moveForward();
      break;
  }
}

// ============================================================
//  PID LINE FOLLOWER
// ============================================================

void followLinePID() {
  // Weighted position: sensors weighted -2,-1,0,+1,+2
  const int weights[5] = {-2, -1, 0, 1, 2};
  float error    = 0.0f;
  int   activeN  = 0;

  for (int i = 0; i < 5; i++) {
    if (sensorLine[i]) {
      error += weights[i];
      activeN++;
    }
  }

  if (activeN > 0) error /= activeN;

  pidIntegral  += error;
  pidIntegral   = constrain(pidIntegral, -50.0f, 50.0f);  // anti-windup

  float derivative = error - pidLastError;
  pidLastError     = error;

  float correction = KP * error + KI * pidIntegral + KD * derivative;
  correction        = constrain(correction, -(float)BASE_SPEED, (float)BASE_SPEED);

  int leftSpeed  = (int)constrain(BASE_SPEED + correction, 0, 255);
  int rightSpeed = (int)constrain(BASE_SPEED - correction, 0, 255);

  setMotorLeft(true, leftSpeed);
  setMotorRight(true, rightSpeed);
}

// ============================================================
//  LOST LINE HANDLING
// ============================================================

void handleLostLine() {
  if (!lineLost) {
    lineLost     = true;
    lineLostTime = millis();
    DEBUG_PRINTLN(F("[LOST] Line lost – moving straight ~2 cm"));
    moveForward();
    return;
  }

  // Still lost after the gap timeout?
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

    // Still nothing → backtrack
    DEBUG_PRINTLN(F("[LOST] Still no line – backtracking"));
    backtrack();
    lineLost     = false;
    lineLostTime = 0;
  }
}

void backtrack() {
  // Reverse ~1 step distance
  setMotorLeft(false, SLOW_SPEED);
  setMotorRight(false, SLOW_SPEED);
  delay(STRAIGHT_GAP_MS * 3);
  stopBot();

  // Record a backtrack step
  recordMove('B');
  optimisePath();

  // Rotate 180° (reuse turn logic)
  turnAround();
}

// ============================================================
//  MOTOR PRIMITIVES
// ============================================================

void moveForward() {
  setMotorLeft(true,  BASE_SPEED);
  setMotorRight(true, BASE_SPEED);
}

void turnLeft() {
  stopBot();
  delay(30);
  setMotorLeft(false, TURN_SPEED);    // left wheel backward
  setMotorRight(true, TURN_SPEED);    // right wheel forward
  delay(TURN_DURATION_MS);
  stopBot();
  delay(30);
}

void turnRight() {
  stopBot();
  delay(30);
  setMotorLeft(true,  TURN_SPEED);    // left wheel forward
  setMotorRight(false, TURN_SPEED);   // right wheel backward
  delay(TURN_DURATION_MS);
  stopBot();
  delay(30);
}

void turnAround() {
  stopBot();
  delay(30);
  setMotorLeft(true,  TURN_SPEED);
  setMotorRight(false, TURN_SPEED);
  delay(TURN_DURATION_MS * 2);        // 180°
  stopBot();
  delay(30);
}

void stopBot() {
  setMotorLeft(true,  STOP_SPEED);
  setMotorRight(true, STOP_SPEED);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
  ledcWrite(PWM_CHANNEL_L, 0);
  ledcWrite(PWM_CHANNEL_R, 0);
}

// ---- Low-level motor setters --------------------------------

void setMotorLeft(bool forward, int speed) {
  speed = constrain(speed, 0, 255);
  if (forward) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  }
  ledcWrite(PWM_CHANNEL_L, speed);
}

void setMotorRight(bool forward, int speed) {
  speed = constrain(speed, 0, 255);
  if (forward) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  }
  ledcWrite(PWM_CHANNEL_R, speed);
}

// ============================================================
//  PATH MEMORY & OPTIMISATION
// ============================================================

void recordMove(char m) {
  if (moveCount >= MAX_MOVES) {
    DEBUG_PRINTLN(F("[MEM] Memory full – optimising before recording"));
    optimisePath();
    if (moveCount >= MAX_MOVES) {
      DEBUG_PRINTLN(F("[MEM] Still full after optimise – oldest move dropped"));
      // Shift left to make room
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

// Remove L+B+R → S  and  R+B+L → S  and  S+B+S → B  etc.
// Standard left-hand-rule maze path compression.
void optimisePath() {
  bool changed = true;
  while (changed) {
    changed = false;
    for (int i = 0; i + 2 < moveCount; i++) {
      char a = moves[i];
      char b = moves[i + 1];
      char c = moves[i + 2];

      char replacement = 0;

      // L + B + R = B  (hit dead end after left, came back, went right → same as going back)
      if (a == 'L' && b == 'B' && c == 'R') replacement = 'B';
      // L + B + S = R
      else if (a == 'L' && b == 'B' && c == 'S') replacement = 'R';
      // S + B + S = B
      else if (a == 'S' && b == 'B' && c == 'S') replacement = 'B';
      // R + B + L = B
      else if (a == 'R' && b == 'B' && c == 'L') replacement = 'B';
      // S + B + L = R
      else if (a == 'S' && b == 'B' && c == 'L') replacement = 'R';
      // R + B + S = L
      else if (a == 'R' && b == 'B' && c == 'S') replacement = 'L';
      // L + B + L = S
      else if (a == 'L' && b == 'B' && c == 'L') replacement = 'S';

      if (replacement != 0) {
        moves[i] = replacement;
        // Remove next 2 entries
        memmove(&moves[i + 1], &moves[i + 3], moveCount - i - 3);
        moveCount -= 2;
        changed = true;
        DEBUG_PRINT(F("[OPT] Compressed path at "));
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
//  WIFI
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
    DEBUG_PRINTLN(F("\n[WIFI] Connection failed – continuing offline"));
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
//  SERVER COMMUNICATION
// ============================================================

void sendToServer(char lastMove) {
  if (WiFi.status() != WL_CONNECTED) {
    ensureWiFi();
    if (WiFi.status() != WL_CONNECTED) return;  // offline – skip silently
  }

  char url[64];
  snprintf(url, sizeof(url), "http://%s:%d/update", SERVER_IP, SERVER_PORT);

  StaticJsonDocument<256> doc;
  doc["move"]             = String(lastMove);
  doc["timestamp"]        = millis();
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
    DEBUG_PRINTLN(http.errorToString(code));
  }
  http.end();

  lastSendTime = millis();
}

// Called when memory is nearly full – ask server for next action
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
    DEBUG_PRINT(F("[HTTP] /getNextMove response: "));
    DEBUG_PRINTLN(payload);

    StaticJsonDocument<64> resp;
    DeserializationError err = deserializeJson(resp, payload);
    http.end();

    if (!err && resp.containsKey("action")) {
      const char* action = resp["action"];
      if (action && strlen(action) > 0) {
        DEBUG_PRINT(F("[SERVER] Action: "));
        DEBUG_PRINTLN(action[0]);
        return action[0];   // 'L', 'R', or 'S'
      }
    }
    DEBUG_PRINTLN(F("[HTTP] Bad JSON in /getNextMove response"));
    return 0;
  }

  DEBUG_PRINT(F("[HTTP] /getNextMove failed code="));
  DEBUG_PRINTLN(code);
  http.end();
  return 0;   // fall through to local logic
}
