#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// Channel 1 is the Bandaid compartment; channel 2 is the other compartment.
// Confirm this mapping against the actual signal-wire connections before
// attaching the compartment linkages.
constexpr uint8_t BANDAID_SERVO_PIN = 10;
constexpr uint8_t OTHER_SERVO_PIN = 9;
constexpr uint8_t DRIVE_LED_PIN = 42;

// Startup positions and ROS-node defaults reported by the team.
// Check that these angles are mechanically safe with the servo linkages removed.
constexpr int SERVO1_DEFAULT_ANGLE = 90;
constexpr int SERVO2_DEFAULT_ANGLE = 90;
constexpr int MIN_COMMAND_ANGLE = 0;
constexpr int MAX_COMMAND_ANGLE = 180;

// The Pi must refresh DRIVE,1 at least every 1.5 seconds while the vehicle is
// actually commanded to move. If that heartbeat stops, the indicator turns off.
constexpr unsigned long DRIVE_HEARTBEAT_TIMEOUT_MS = 1500;
constexpr unsigned long LED_TOGGLE_INTERVAL_MS = 300;

Servo bandaidServo;
Servo otherServo;

char inputLine[48];
size_t inputLength = 0;
bool discardingLongLine = false;

bool driveActive = false;
bool ledState = false;
unsigned long lastDriveHeartbeatMs = 0;
unsigned long lastLedToggleMs = 0;

bool parseInteger(const char *text, long &value) {
  if (text == nullptr || *text == '\0') {
    return false;
  }

  char *end = nullptr;
  value = strtol(text, &end, 10);
  return end != text && *end == '\0';
}

void setDriveActive(bool active) {
  driveActive = active;
  if (active) {
    lastDriveHeartbeatMs = millis();
    Serial.println(F("OK:D=1"));
  } else {
    ledState = false;
    digitalWrite(DRIVE_LED_PIN, LOW);
    Serial.println(F("OK:D=0"));
  }
}

void processLine(char *line) {
  char *comma = strchr(line, ',');
  if (comma == nullptr) {
    Serial.println(F("ERR:FORMAT"));
    return;
  }

  *comma = '\0';
  const char *valueText = comma + 1;
  long value = 0;
  if (!parseInteger(valueText, value)) {
    Serial.println(F("ERR:VALUE"));
    return;
  }

  // Drive-state protocol: D,1 heartbeat while moving; D,0 when stopped.
  if (strcmp(line, "D") == 0) {
    if (value == 1) {
      setDriveActive(true);
    } else if (value == 0) {
      setDriveActive(false);
    } else {
      Serial.println(F("ERR:DRIVE_STATE"));
    }
    return;
  }

  // Servo protocol used by mega_servo_node.py: servo ID, target angle.
  // Each request writes to exactly one Servo object. The other channel is not
  // written, reset, or otherwise changed by this command.
  if (value < MIN_COMMAND_ANGLE || value > MAX_COMMAND_ANGLE) {
    Serial.println(F("ERR:ANGLE"));
    return;
  }

  if (strcmp(line, "1") == 0) {
    bandaidServo.write(static_cast<int>(value));
    Serial.print(F("OK:S1="));
    Serial.println(value);
  } else if (strcmp(line, "2") == 0) {
    otherServo.write(static_cast<int>(value));
    Serial.print(F("OK:S2="));
    Serial.println(value);
  } else {
    Serial.println(F("ERR:SERVO_ID"));
  }
}

void readSerialLines() {
  while (Serial.available() > 0) {
    const char incoming = static_cast<char>(Serial.read());

    if (incoming == '\r') {
      continue;
    }

    if (incoming == '\n') {
      if (discardingLongLine) {
        Serial.println(F("ERR:LINE_TOO_LONG"));
      } else if (inputLength > 0) {
        inputLine[inputLength] = '\0';
        processLine(inputLine);
      }
      inputLength = 0;
      discardingLongLine = false;
      continue;
    }

    if (!discardingLongLine) {
      if (inputLength < sizeof(inputLine) - 1) {
        inputLine[inputLength++] = incoming;
      } else {
        discardingLongLine = true;
      }
    }
  }
}

void updateDriveIndicator() {
  const unsigned long now = millis();

  if (driveActive && now - lastDriveHeartbeatMs > DRIVE_HEARTBEAT_TIMEOUT_MS) {
    driveActive = false;
  }

  if (!driveActive) {
    if (ledState) {
      ledState = false;
      digitalWrite(DRIVE_LED_PIN, LOW);
    }
    return;
  }

  if (now - lastLedToggleMs >= LED_TOGGLE_INTERVAL_MS) {
    lastLedToggleMs = now;
    ledState = !ledState;
    digitalWrite(DRIVE_LED_PIN, ledState ? HIGH : LOW);
  }
}

void setup() {
  pinMode(DRIVE_LED_PIN, OUTPUT);
  digitalWrite(DRIVE_LED_PIN, LOW);

  bandaidServo.attach(BANDAID_SERVO_PIN);
  otherServo.attach(OTHER_SERVO_PIN);

  // Initialize each servo once at boot. Normal loop iterations never rewrite
  // servo positions; only a matching ID,angle command changes that servo.
  bandaidServo.write(SERVO1_DEFAULT_ANGLE);
  otherServo.write(SERVO2_DEFAULT_ANGLE);

  Serial.begin(115200);
}

void loop() {
  readSerialLines();
  updateDriveIndicator();
}
