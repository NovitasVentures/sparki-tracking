/*
 * sparki_gaze_firmware
 *
 * Serial protocol (115200 baud):
 *
 *   PC -> Sparki:
 *     M<left>,<right>\n   motor speeds [-100, 100], positive = forward
 *     H<angle>\n          head servo [-80, 80] degrees
 *     S\n                 stop motors immediately
 *
 *   Sparki -> PC (~10 Hz):
 *     US<cm>\n            ultrasonic distance in cm (999 = no return)
 *     IR<left>,<center>,<right>\n   IR line sensors [0=black, ~1000=white]
 */

#include <Sparki.h>

static const unsigned long SENSOR_INTERVAL_MS = 100;
static unsigned long last_sensor_ms = 0;

static int motor_left  = 0;
static int motor_right = 0;

void setup() {
  Serial.begin(115200);
  sparki.begin();
  sparki.servo(SERVO_CENTER);
  sparki.motorStop(MOTOR_LEFT);
  sparki.motorStop(MOTOR_RIGHT);
}

void loop() {
  handle_serial();
  apply_motors();
  publish_sensors();
}

// ── serial input ──────────────────────────────────────────────────────────────

void handle_serial() {
  static char buf[32];
  static uint8_t pos = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (pos > 0) {
        buf[pos] = '\0';
        parse_command(buf);
        pos = 0;
      }
    } else if (pos < sizeof(buf) - 1) {
      buf[pos++] = c;
    }
  }
}

void parse_command(const char* cmd) {
  if (cmd[0] == 'M') {
    int l, r;
    if (sscanf(cmd + 1, "%d,%d", &l, &r) == 2) {
      motor_left  = constrain(l, -100, 100);
      motor_right = constrain(r, -100, 100);
    }
  } else if (cmd[0] == 'H') {
    int angle;
    if (sscanf(cmd + 1, "%d", &angle) == 1) {
      sparki.servo(constrain(angle, -80, 80));
    }
  } else if (cmd[0] == 'S') {
    motor_left  = 0;
    motor_right = 0;
  }
}

// ── motor output ──────────────────────────────────────────────────────────────

void apply_motors() {
  // Left wheel: DIR_CCW = forward, DIR_CW = backward
  if (motor_left > 0) {
    sparki.motorRotate(MOTOR_LEFT, DIR_CCW, motor_left);
  } else if (motor_left < 0) {
    sparki.motorRotate(MOTOR_LEFT, DIR_CW, -motor_left);
  } else {
    sparki.motorStop(MOTOR_LEFT);
  }

  // Right wheel: DIR_CW = forward, DIR_CCW = backward
  if (motor_right > 0) {
    sparki.motorRotate(MOTOR_RIGHT, DIR_CW, motor_right);
  } else if (motor_right < 0) {
    sparki.motorRotate(MOTOR_RIGHT, DIR_CCW, -motor_right);
  } else {
    sparki.motorStop(MOTOR_RIGHT);
  }
}

// ── sensor uplink ─────────────────────────────────────────────────────────────

void publish_sensors() {
  unsigned long now = millis();
  if (now - last_sensor_ms < SENSOR_INTERVAL_MS) return;
  last_sensor_ms = now;

  float dist_cm = sparki.ping();
  if (dist_cm < 0) dist_cm = 999.0;
  Serial.print("US");
  Serial.println(dist_cm, 1);

  Serial.print("IR");
  Serial.print(sparki.edgeLeft());
  Serial.print(",");
  Serial.print(sparki.lineCenter());
  Serial.print(",");
  Serial.println(sparki.edgeRight());
}
