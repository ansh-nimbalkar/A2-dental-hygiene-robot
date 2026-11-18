// End-effector servo controller for dental_tool_control.
// Receives "S <angle>\n" over USB serial, moves the servo, replies "OK <angle>\n".
// Anything else gets "ERR <reason>\n".
//
// Servo: SF3218MG, 270 deg over 500-2500 us. Angles are physical degrees.
// Key v10: UNLOCK = 0 deg, LOCK = 80 deg, stop wall at 82.5 deg.

#include <Servo.h>

const int SERVO_PIN = 3;               // Teensy pin 3 -> I/O box D1 -> wrist D1 -> servo signal
const int START_ANGLE = 0;             // unlocked at power-up, so a racked tool is never grabbed
const int MAX_ANGLE = 82;              // just short of the v10 stop wall (use 110 for the v7 key)
const unsigned long SETTLE_MS = 800;   // time for the servo to reach position

const int PULSE_MIN_US = 500;          // pulse at 0 deg
const int PULSE_MAX_US = 2500;         // pulse at 270 deg
const int SERVO_RANGE_DEG = 270;

Servo servo;
String line;

int angleToPulse(int angle) {
  return PULSE_MIN_US + (long)angle * (PULSE_MAX_US - PULSE_MIN_US) / SERVO_RANGE_DEG;
}

void setup() {
  Serial.begin(9600);                  // must match baud_rate in the ROS node
  servo.attach(SERVO_PIN, PULSE_MIN_US, PULSE_MAX_US);
  servo.writeMicroseconds(angleToPulse(START_ANGLE));
}

void handle(const String &cmd) {
  delay(50);
  if (!cmd.startsWith("S ")) {
    Serial.println("ERR unknown_command");
    return;
  }
  String arg = cmd.substring(2);
  arg.trim();
  if (arg.length() == 0) {
    Serial.println("ERR missing_angle");
    return;
  }
  for (unsigned int i = 0; i < arg.length(); ++i) {
    if (!isDigit(arg[i])) {               // toInt() would turn garbage into 0 deg
      Serial.println("ERR bad_angle");
      return;
    }
  }
  int angle = arg.toInt();
  if (angle < 0 || angle > MAX_ANGLE) {
    Serial.println("ERR angle_out_of_range");
    return;
  }
  servo.writeMicroseconds(angleToPulse(angle));
  delay(SETTLE_MS);
  Serial.print("OK ");
  Serial.println(angle);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      handle(line);
      line = "";
    } else if (line.length() < 32) {
      line += c;
    }
  }
}
