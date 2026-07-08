/*
  Rover receiver code
  --------------------
  This runs on the ESP32 mounted on the rover. It listens for commands
  from the glove over ESP-NOW and drives the motors (through an L298N
  driver) accordingly. Also handles obstacle detection using 2 ultrasonic
  sensors in front and 1 IR sensor at the back, so it won't just drive
  into a wall because the glove said "go forward".

  Stuff I added after actually testing this and seeing what broke:

  - If the glove goes out of range or gets turned off mid-drive, the
    rover was just continuing on the last command forever. Added a
    timeout so it stops if it hasn't heard from the glove in a bit.

  - The ultrasonic sensors kept giving random false obstacle readings,
    turned out to be electrical noise from the motors messing with them.
    Fixed by taking a few readings and using the middle one instead of
    trusting a single reading, plus requiring several clear readings in
    a row before it "trusts" the path is open again.

  - If only one side sensor sees something, it steers away instead of
    just stopping completely.

  There's also a hidden dance mode (triggered by the glove's button)
  that plays the Mario theme through a buzzer while twitching the
  motors - not needed for it to work, just added it for fun.
*/

#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <esp_wifi.h>

// need these to turn off the brownout detector - explained in setup()
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// motor driver (L298N) pins
#define IN1 27 // left motor forward
#define IN2 14 // left motor backward
#define IN3 25 // right motor forward
#define IN4 26 // right motor backward
#define ENA 32 // left motor speed (PWM)
#define ENB 33 // right motor speed (PWM)

#define TRIG_LEFT 4
#define ECHO_LEFT 18
#define TRIG_RIGHT 12
#define ECHO_RIGHT 13
#define BUZZER_PIN 5
#define IR_PIN 15

#define DANCE_SPEED 220

LiquidCrystal_I2C lcd(0x27, 16, 2);
unsigned long lastLcdUpdate = 0;

// has to match the struct on the glove side exactly or the data gets
// scrambled when it arrives
typedef struct struct_message {
  int direction;
  int driveMode;
} struct_message;

struct_message myData;

volatile bool packetEverReceived = false;
volatile unsigned long lastPacketMillis = 0;

int targetSpeed = 0;
int currentPwm = 0;
String currentModeText = "STOP ";

// obstacle "lock" - starts true so the rover doesn't drive off blind
// the second it boots up before the sensors even take a first reading
bool fwdLocked = true;
bool rearLocked = false;
int clearFrames = 0;
int rearClearFrames = 0;

// dance mode stuff
unsigned long lastDanceStep = 0;
int danceStepIndex = 0;
const int totalMarioNotes = 20;
int marioNotes[] = {659, 659, 0, 659, 0, 523, 659, 0, 784, 0, 392, 0, 262, 392, 330, 294, 330, 392, 523, 440};
int marioDur[]   = {120, 120, 120, 120, 120, 120, 120, 120, 150, 150, 250, 250, 200, 200, 200, 200, 200, 200, 200, 200};

// this function gets called automatically whenever a packet shows up,
// don't need to check for new data manually anywhere in loop()
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  memcpy(&myData, incomingData, sizeof(myData));
  packetEverReceived = true;
  lastPacketMillis = millis();
}

// one ultrasonic ping - motor noise can mess up a single reading
// sometimes which is why I don't trust just one (see readUltrasonic below)
long readUltrasonicRaw(int trig, int echo, unsigned int timeoutUs) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long duration = pulseIn(echo, HIGH, timeoutUs);

  if (duration == 0) return 999; // no echo back = nothing in range

  return duration * 0.034 / 2; // convert time to distance in cm
}

// takes 3 quick pings and returns the middle value (median) - this way
// if one reading gets corrupted by motor noise it just gets ignored
// instead of triggering a false stop
long readUltrasonic(int trig, int echo, unsigned int timeoutUs) {
  long a = readUltrasonicRaw(trig, echo, timeoutUs);
  delayMicroseconds(500);
  long b = readUltrasonicRaw(trig, echo, timeoutUs);
  delayMicroseconds(500);
  long c = readUltrasonicRaw(trig, echo, timeoutUs);

  if (a > b) { long t = a; a = b; b = t; }
  if (b > c) { long t = b; b = c; c = t; }
  if (a > b) { long t = a; a = b; b = t; }
  return b;
}

// ramp the speed up/down gradually instead of jumping straight to the
// target value - felt way less jerky once I added this
void applySmoothSpeed(int target) {
  if (target == 0) {
    currentPwm = 0;
  } else if (currentPwm < target) {
    currentPwm += 60;
    if (currentPwm > target) currentPwm = target;
  } else if (currentPwm > target) {
    currentPwm -= 60;
    if (currentPwm < target) currentPwm = target;
  }
  analogWrite(ENA, currentPwm);
  analogWrite(ENB, currentPwm);
}

// the right side motors are wired backwards compared to the left side,
// so the HIGH/LOW is flipped here to make both sides agree on "forward"
void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}
void driveForward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}
void driveBackward() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}
void spinLeft() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
}
void spinRight() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void setup() {
  // the motors pull enough current on startup/direction change that it
  // was tripping the ESP32's brownout detector and randomly rebooting
  // the board. turning it off here since the voltage dip isn't actually
  // dangerous to the board itself (also added a decoupling cap on the
  // hardware side to help with this too)
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(500);

  Serial.print("Rover MAC: ");
  Serial.println(WiFi.macAddress()); // paste this into the glove code

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG_LEFT, OUTPUT); pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);
  pinMode(IR_PIN, INPUT_PULLUP);

  ledcAttach(BUZZER_PIN, 2000, 8);

  Wire.begin(); // this has to happen before lcd.init() or the LCD won't work
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("SYSTEM WAKING...");

  ledcWriteTone(BUZZER_PIN, 659); delay(150);
  ledcWriteTone(BUZZER_PIN, 784); delay(200);
  ledcWriteTone(BUZZER_PIN, 0);
  lcd.clear();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW failed to start");
    lcd.setCursor(0, 0);
    lcd.print("ESPNOW INIT FAIL");
    return;
  }
  Serial.println("ESP-NOW ready");
  esp_now_register_recv_cb(OnDataRecv);
}

void loop() {

  // if we've heard from the glove before but nothing in the last 500ms,
  // force a stop - without this, losing the connection mid-drive means
  // the rover just keeps going on whatever the last command was
  const unsigned long LINK_TIMEOUT_MS = 500;
  if (packetEverReceived && (millis() - lastPacketMillis > LINK_TIMEOUT_MS)) {
    myData.direction = 0;
    myData.driveMode = 2;
  }

  Serial.print("dir: "); Serial.print(myData.direction);
  Serial.print("  mode: "); Serial.print(myData.driveMode);
  Serial.print("  everRx: "); Serial.print(packetEverReceived);
  Serial.print("  msSinceLastRx: "); Serial.println(millis() - lastPacketMillis);

  // figure out target speed from the command
  if (myData.direction == 0) {
    targetSpeed = 0;
    currentModeText = "STOP ";
  } else {
    if (myData.driveMode == 1)      targetSpeed = 100;
    else if (myData.driveMode == 2) targetSpeed = 150;
    else                            targetSpeed = 255;
  }

  // turning needs more power than driving straight or it barely moves -
  // found this out the hard way, a gentle tilt wasn't enough to actually
  // turn the rover
  const int TURN_MIN_SPEED = 170;
  const int TURN_MAX_SPEED = 200;
  if (myData.direction == 3 || myData.direction == 4) {
    if (targetSpeed < TURN_MIN_SPEED) targetSpeed = TURN_MIN_SPEED;
    if (targetSpeed > TURN_MAX_SPEED) targetSpeed = TURN_MAX_SPEED;
  }

  // rear IR sensor has a short range so cap reverse speed to give more
  // reaction time before hitting something behind us
  const int REVERSE_MAX_SPEED = 150;
  if (myData.direction == 2 && targetSpeed > REVERSE_MAX_SPEED) {
    targetSpeed = REVERSE_MAX_SPEED;
  }

  // dance mode uses a shorter sensor timeout, just needs to know
  // "something's close" not exact distance, keeps it in sync with the music
  unsigned int sensorTimeoutUs = (myData.direction == 5) ? 1800 : 6000;

  long distLeft = readUltrasonic(TRIG_LEFT, ECHO_LEFT, sensorTimeoutUs);
  delay(10); // gap so the two sensors don't pick up each other's echo
  long distRight = readUltrasonic(TRIG_RIGHT, ECHO_RIGHT, sensorTimeoutUs);
  int irState = digitalRead(IR_PIN);

  // lock forward driving immediately if something's close
  if ((distLeft > 0 && distLeft <= 30) || (distRight > 0 && distRight <= 30)) {
    fwdLocked = true;
    clearFrames = 0;
  }

  // need 5 clear readings in a row before unlocking again - one good
  // reading isn't enough, learned this after the sensor kept flickering
  // between "clear" and "blocked" on edge cases. 999 counts as clear
  // too (999 = no echo came back = nothing in range)
  if (fwdLocked) {
    if ((distLeft > 40 || distLeft == 999) && (distRight > 40 || distRight == 999)) {
      clearFrames++;
      if (clearFrames >= 5) {
        fwdLocked = false;
        clearFrames = 0;
      }
    } else {
      clearFrames = 0;
    }
  }

  // same idea for the rear IR sensor (LOW = it sees something)
  if (irState == LOW) {
    rearLocked = true;
    rearClearFrames = 0;
  } else if (rearLocked) {
    rearClearFrames++;
    if (rearClearFrames >= 5) {
      rearLocked = false;
      rearClearFrames = 0;
    }
  }

  // front obstacle kill switch, with basic steer-away logic
  if (fwdLocked && (myData.direction == 1 || myData.direction == 5)) {
    bool leftBlocked  = (distLeft  > 0 && distLeft  <= 30);
    bool rightBlocked = (distRight > 0 && distRight <= 30);

    if (myData.direction == 1 && leftBlocked && !rightBlocked) {
      spinRight(); // something on the left, so steer right
      targetSpeed = 130;
      applySmoothSpeed(targetSpeed);
      currentModeText = "AVOID>";
      ledcWriteTone(BUZZER_PIN, 0);
    }
    else if (myData.direction == 1 && rightBlocked && !leftBlocked) {
      spinLeft(); // something on the right, so steer left
      targetSpeed = 130;
      applySmoothSpeed(targetSpeed);
      currentModeText = "<AVOID";
      ledcWriteTone(BUZZER_PIN, 0);
    }
    else {
      // blocked both sides, or dancing, just stop
      stopMotors();
      targetSpeed = 0;
      currentModeText = "BLOCKED";
      ledcWriteTone(BUZZER_PIN, 0);
    }
  }

  // rear obstacle kill switch
  else if (rearLocked && myData.direction == 2) {
    stopMotors();
    targetSpeed = 0;
    currentModeText = "REAR   ";
  }

  // normal driving / dance mode
  else {
    if (myData.direction != 5) {
      ledcWriteTone(BUZZER_PIN, 0); // keep quiet unless dancing
    }

    if (myData.direction == 1) {
      driveForward();
      currentModeText = "FWD  ";
    }
    else if (myData.direction == 2) {
      driveBackward();
      currentModeText = "BACK ";
    }
    else if (myData.direction == 3) {
      spinLeft();
      currentModeText = "LEFT ";
    }
    else if (myData.direction == 4) {
      spinRight();
      currentModeText = "RIGHT";
    }

    // mario dance sequence, written so it doesn't block the rest of loop()
    else if (myData.direction == 5) {
      currentModeText = "DANCE";
      targetSpeed = DANCE_SPEED;

      if (millis() - lastDanceStep > marioDur[danceStepIndex]) {
        lastDanceStep = millis();
        int currentFreq = marioNotes[danceStepIndex];

        if (currentFreq == 0) {
          // this is a musical rest, go quiet and pause for this beat
          ledcWriteTone(BUZZER_PIN, 0);
          stopMotors();
        } else {
          ledcWriteTone(BUZZER_PIN, currentFreq);

          // twitch one side at a time instead of both motors together
          if (danceStepIndex % 4 < 2) {
            digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
            digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
          } else {
            digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
            digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
          }
        }

        danceStepIndex++;
        if (danceStepIndex >= totalMarioNotes) danceStepIndex = 0;
      }
    }
    else {
      stopMotors();
      targetSpeed = 0;
      currentModeText = "STOP ";
    }

    applySmoothSpeed(targetSpeed);
  }

  // update LCD every 500ms so it's not being rewritten constantly
  if (millis() - lastLcdUpdate > 500) {
    lcd.setCursor(0, 0);
    lcd.print("MODE: ");
    lcd.print(currentModeText);
    lcd.print("   ");

    lcd.setCursor(0, 1);
    lcd.print("L:");
    if (distLeft == 999) lcd.print("-- ");
    else { lcd.print(distLeft); lcd.print("cm "); }

    lcd.print(" R:");
    if (distRight == 999) lcd.print("-- ");
    else { lcd.print(distRight); lcd.print("cm   "); }

    lastLcdUpdate = millis();
  }
}
