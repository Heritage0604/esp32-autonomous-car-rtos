// ESP32-SAFE MOTOR PINS
int motor_enA = 33;
int motor_in1 = 25;
int motor_in2 = 26;

int motor_enB = 13;
int motor_in3 = 27; // Careful with this pin on boot!
int motor_in4 = 14;

int freq = 20000;
const int resolution = 8;
const int MAXSPEED = 255;

void setupMotors() {
  ledcAttach(motor_enA, freq, resolution);
  ledcAttach(motor_enB, freq, resolution);

  pinMode(motor_in1, OUTPUT);
  pinMode(motor_in2, OUTPUT);
  pinMode(motor_in3, OUTPUT);
  pinMode(motor_in4, OUTPUT);

  stopMotors();
}

static inline void setSpeed(int a, int b) {
  a = constrain(a, 0, 255);
  b = constrain(b, 0, 255);
  ledcWrite(motor_enA, a);
  ledcWrite(motor_enB, b);
}

void moveForward(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, 0, 255);
  setSpeed(motorSpeed, motorSpeed);

  // Both motors forward
  digitalWrite(motor_in1, HIGH);
  digitalWrite(motor_in2, LOW);

  digitalWrite(motor_in3, LOW);
  digitalWrite(motor_in4, HIGH);
}

void moveBackward(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, 0, 255);
  setSpeed(motorSpeed, motorSpeed);

  // Both motors backward
  digitalWrite(motor_in1, LOW);
  digitalWrite(motor_in2, HIGH);

  digitalWrite(motor_in3, HIGH);
  digitalWrite(motor_in4, LOW);
}

// Spin-in-place RIGHT: left forward, right backward
void turnRight() {
  setSpeed(MAXSPEED, MAXSPEED);

  digitalWrite(motor_in1, HIGH);
  digitalWrite(motor_in2, LOW);

  digitalWrite(motor_in3, HIGH);
  digitalWrite(motor_in4, LOW);
}

// Spin-in-place LEFT: left backward, right forward
void turnLeft() {
  setSpeed(MAXSPEED, MAXSPEED);
  digitalWrite(motor_in1, LOW);
  digitalWrite(motor_in2, HIGH);

  digitalWrite(motor_in3, LOW);
  digitalWrite(motor_in4, HIGH);
}

void stopMotors() {
  setSpeed(0, 0);

  digitalWrite(motor_in1, LOW);
  digitalWrite(motor_in2, LOW);
  digitalWrite(motor_in3, LOW);
  digitalWrite(motor_in4, LOW);
}
