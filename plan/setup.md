// ===== MOTOR PINS =====
#define ENA 23
#define IN1 18
#define IN2 19
#define IN3 21
#define IN4 22
#define ENB 5

// ===== SENSOR PINS =====
#define S1 34
#define S2 35
#define S3 32
#define S4 33
#define S5 25

// ===== PID VARIABLES =====
float Kp = 25;
float Ki = 0;
float Kd = 15;

int lastError = 0;
int baseSpeed = 180;
int integral = 0;

// ===== MOTOR CONTROL =====
void setMotor(int leftSpeed, int rightSpeed) {

  // LEFT MOTOR
  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    leftSpeed = -leftSpeed;
  }

  // RIGHT MOTOR
  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    rightSpeed = -rightSpeed;
  }

  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}

// ===== READ SENSOR POSITION =====
int readLine() {
  int s1 = digitalRead(S1);
  int s2 = digitalRead(S2);
  int s3 = digitalRead(S3);
  int s4 = digitalRead(S4);
  int s5 = digitalRead(S5);

  int position = 0;
  int sum = s1 + s2 + s3 + s4 + s5;

  if (sum == 0) return lastError; // line lost

  if (s1) position -= 2;
  if (s2) position -= 1;
  if (s4) position += 1;
  if (s5) position += 2;

  return position;
}

// ===== SETUP =====
void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
  pinMode(S5, INPUT);
}

// ===== LOOP =====
void loop() {

  int position = readLine();

  int error = position;

  // PID calculations
  integral += error;
  int derivative = error - lastError;

  int correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  // Motor speeds
  int leftSpeed = baseSpeed + correction;
  int rightSpeed = baseSpeed - correction;

  setMotor(leftSpeed, rightSpeed);

  lastError = error;
}