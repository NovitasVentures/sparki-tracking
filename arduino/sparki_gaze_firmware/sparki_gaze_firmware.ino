/*
 * sparki_gaze_firmware
 *
 * Serial protocol (115200 baud):
 *
 *   PC -> Sparki:
 *     M<left>,<right>\n   motor speeds [-100, 100]
 *     H<angle>\n          head servo [-90, 90] degrees
 *     S\n                 stop motors immediately
 *
 *   Sparki -> PC (~10 Hz):
 *     US<cm>\n            ultrasonic distance, float
 *     IR<left>,<center>,<right>\n   IR sensor readings [0, 1000]
 */

#include <Sparki.h>

// Sensor publish interval
static const unsigned long SENSOR_INTERVAL_MS = 100;

static unsigned long last_sensor_ms = 0;

// Current motor state — reapplied each loop so Sparki doesn't coast forever
static int motor_left  = 0;
static int motor_right = 0;

void setup() {
  Serial.begin(115200);
  sparki.begin();
  sparki.servo(SERVO_CENTER);
  sparki.motors(0, 0);
}

void loop() {
  handle_serial();
  apply_motors();
  publish_sensors();
}

// ── serial input ─────────────────────────────────────────────────────────────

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
    // M<left>,<right>
    int l, r;
    if (sscanf(cmd + 1, "%d,%d", &l, &r) == 2) {
      motor_left  = constrain(l, -100, 100);
      motor_right = constrain(r, -100, 100);
    }
  } else if (cmd[0] == 'H') {
    // H<angle>
    int angle;
    if (sscanf(cmd + 1, "%d", &angle) == 1) {
      angle = constrain(angle, -80, 80);
      sparki.servo(angle);
    }
  } else if (cmd[0] == 'S') {
    motor_left  = 0;
    motor_right = 0;
  }
}

// ── motor output ─────────────────────────────────────────────────────────────

void apply_motors() {
  // Sparki motors(): positive = forward for each side
  sparki.motors(motor_left, motor_right);
}

// ── sensor uplink ─────────────────────────────────────────────────────────────

void publish_sensors() {
  unsigned long now = millis();
  if (now - last_sensor_ms < SENSOR_INTERVAL_MS) return;
  last_sensor_ms = now;

  // Ultrasonic — sparki.ping() returns cm, -1 on timeout
  float dist_cm = sparki.ping();
  if (dist_cm < 0) dist_cm = 999.0;
  Serial.print("US");
  Serial.println(dist_cm, 1);

  // IR line sensors (0 = black/line, ~1000 = white/open)
  int ir_left   = sparki.edgeLeft();
  int ir_center = sparki.edgeCenter();
  int ir_right  = sparki.edgeRight();
  Serial.print("IR");
  Serial.print(ir_left);
  Serial.print(",");
  Serial.print(ir_center);
  Serial.print(",");
  Serial.println(ir_right);
}
