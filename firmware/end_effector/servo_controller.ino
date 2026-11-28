// Servo controller for dental_tool_control: end effector key and rack gripper.
// Receives "S <ch> <angle>\n" over USB serial, moves that servo, replies "OK <ch> <angle>\n".
// Anything else gets "ERR <reason>\n" and nothing moves.
//
// Servos: SF3218MG, 270 deg over 500-2500 us. Angles are physical degrees.
// Channel 0: end effector key, pin 3 -> box D1 -> wrist D1. Logical UNLOCK=0, LOCK=55.
//            KEY_REVERSED maps these to physical 55 and 0 degrees respectively.
// Channel 1: rack gripper (brush station), pin 5. Power from box 5V, ground to box data 0 GND.
//            Rack v11: OPEN=0, HOLD=100, CLAMP=102 (logical degrees).
// Both servos share the box 5V, so the ROS node only moves one at a time. Note the rack servo still
// draws holding current while clamped, so check the box 5V can supply about 3 A.
//
// Rack direction check at assembly: fit the horn with the servo at 0, then send "S 1 10".
// The jaws should move inwards. If they move outwards, the servo turns the other way:
// set RACK_REVERSED to true, re-flash, then take the pinion off, let the servo go to OPEN
// (it now sits at physical RACK_SPAN), and refit the pinion with the jaws fully open.
// The node still sends 0 = OPEN and HOLD = closed; this sketch flips the angle for the servo.

#include <Servo.h>

const unsigned long SETTLE_MS = 800;   // time for a servo to reach position

const int PULSE_MIN_US = 500;          // pulse at 0 deg
const int PULSE_MAX_US = 2500;         // pulse at 270 deg
const int SERVO_RANGE_DEG = 270;

const int NUM_CH = 2;
const int KEY_CH = 0;
const int RACK_CH = 1;

const int RACK_HOLD  = 100;              // jaws touching a seated shank, no squeeze
const int RACK_CLAMP = 102;             // tested grip angle
const bool RACK_REVERSED = false;
const int RACK_MAX   = RACK_CLAMP + 2;  // cap: nothing should ever ask for more
const int RACK_SPAN  = RACK_MAX;        // physical travel used, for the reversed case

const bool KEY_REVERSED = true;
const int  KEY_SPAN     = 55;   // physical angle of the old "lock" position, which is really unlock


const int PINS[NUM_CH]      = {3, 5};
const int MIN_DEG[NUM_CH]   = {0, 0};
const int MAX_DEG[NUM_CH] = {KEY_SPAN, RACK_MAX};  // bounded key span; rack CLAMP + 2
const int START_DEG[NUM_CH] = {0, RACK_CLAMP};      // key unlocked, parked tool stays clamped until pickup

Servo servos[NUM_CH];
String line;

int angleToPulse(int angle) {
  return PULSE_MIN_US + (long)angle * (PULSE_MAX_US - PULSE_MIN_US) / SERVO_RANGE_DEG;
}

// Commanded angle (0 = OPEN for the rack) -> physical servo angle.
int physicalAngle(int ch, int angle) {
  if (ch == RACK_CH && RACK_REVERSED) return RACK_SPAN - angle;
  if (ch == KEY_CH  && KEY_REVERSED)  return KEY_SPAN  - angle;
  return angle;
}

void moveTo(int ch, int angle) {
  servos[ch].writeMicroseconds(angleToPulse(physicalAngle(ch, angle)));
}

void setup() {
  Serial.begin(9600);                  // must match baud_rate in the ROS node
  for (int ch = 0; ch < NUM_CH; ++ch) {
    servos[ch].attach(PINS[ch], PULSE_MIN_US, PULSE_MAX_US);
    moveTo(ch, START_DEG[ch]);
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
  if (angle < MIN_DEG[ch] || angle > MAX_DEG[ch]) {
    Serial.println("ERR angle_out_of_range");
    return;
  }
  moveTo(ch, angle);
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
