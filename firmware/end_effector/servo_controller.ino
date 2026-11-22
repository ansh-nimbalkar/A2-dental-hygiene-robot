// Servo controller for dental_tool_control: end effector key and rack gripper.
// Receives "S <ch> <angle>\n" over USB serial, moves that servo, replies "OK <ch> <angle>\n".
// Anything else gets "ERR <reason>\n" and nothing moves.
//
// Servos: SF3218MG, 270 deg over 500-2500 us. Angles are physical degrees.
// Channel 0: end effector key, pin 3 -> box D1 -> wrist D1. Key v10: UNLOCK = 0, LOCK = 80, wall at 82.5.
// Channel 1: rack gripper (brush station), pin 23. Power from box 5V, ground to box data 0 GND.
// Both servos share the box 5V, so the ROS node only moves one at a time.

#include <Servo.h>

const unsigned long SETTLE_MS = 800;   // time for a servo to reach position

const int PULSE_MIN_US = 500;          // pulse at 0 deg
const int PULSE_MAX_US = 2500;         // pulse at 270 deg
const int SERVO_RANGE_DEG = 270;

const int NUM_CH = 2;
const int RACK_HOLD = 82;              // calibrate: rack jaws just touch a seated shank

const int PINS[NUM_CH]      = {3, 23};
const int MAX_DEG[NUM_CH]   = {82, RACK_HOLD + 8};  // key: short of the v10 wall; rack: HOLD + 8
const int START_DEG[NUM_CH] = {0, RACK_HOLD};       // key unlocked, rack holding a parked tool

Servo servos[NUM_CH];
String line;

int angleToPulse(int angle) {
  return PULSE_MIN_US + (long)angle * (PULSE_MAX_US - PULSE_MIN_US) / SERVO_RANGE_DEG;
}

void setup() {
  Serial.begin(9600);                  // must match baud_rate in the ROS node
  for (int ch = 0; ch < NUM_CH; ++ch) {
    servos[ch].attach(PINS[ch], PULSE_MIN_US, PULSE_MAX_US);
    servos[ch].writeMicroseconds(angleToPulse(START_DEG[ch]));
    delay(SETTLE_MS);                  // one at a time so both never start together
  }
}

// Reads one whole number (1 to 3 digits) from s starting at i. Returns -1 if there isn't one.
int readUInt(const String &s, unsigned int &i) {
  while (i < s.length() && s[i] == ' ') ++i;
  unsigned int start = i;
  while (i < s.length() && isDigit(s[i])) ++i;
  if (i == start || i - start > 3) return -1;
  return s.substring(start, i).toInt();
}

void handle(const String &cmd) {
  delay(50);
  if (!cmd.startsWith("S ")) {
    Serial.println("ERR unknown_command");
    return;
  }
  unsigned int i = 2;
  int ch = readUInt(cmd, i);
  int angle = readUInt(cmd, i);
  while (i < cmd.length() && cmd[i] == ' ') ++i;
  if (ch < 0 || angle < 0 || i != cmd.length()) {   // missing field or trailing junk
    Serial.println("ERR bad_command");
    return;
  }
  if (ch >= NUM_CH) {
    Serial.println("ERR bad_channel");
    return;
  }
  if (angle > MAX_DEG[ch]) {
    Serial.println("ERR angle_out_of_range");
    return;
  }
  servos[ch].writeMicroseconds(angleToPulse(angle));
  delay(SETTLE_MS);
  Serial.print("OK ");
  Serial.print(ch);
  Serial.print(' ');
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
