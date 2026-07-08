/*
  Glove transmitter code
  -----------------------
  This runs on the ESP32 that reads my hand movement (MPU6050 sensor)
  and sends a command to the rover's ESP32 wirelessly using ESP-NOW.

  ESP-NOW basically lets two ESP32s talk directly to each other without
  needing a WiFi router in between - both boards just need to know each
  other's MAC address. Way less lag than normal WiFi for this kind of
  real-time control.

  Big thing I had to figure out: the accelerometer alone was super
  jittery when I first tested it (just reading tilt angle from gravity).
  So I'm also using the gyroscope and blending both readings together
  (this is called a "complementary filter" - looked this up, it's a
  simple way to combine a noisy-but-accurate sensor with a smooth-but-
  drifting one). Gyro gives smooth short term movement, accelerometer
  corrects it slowly so it doesn't drift off over time.
*/

#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_wifi.h>
#include <math.h>

// I2C pins for the MPU6050
#define SDA_PIN 26
#define SCL_PIN 25
const int MPU_ADDR = 0x68; // this is the default I2C address for MPU6050

int16_t accelX, accelY, accelZ;
int16_t gyroX, gyroY; // not using gyroZ, don't need yaw for this

#define DANCE_BTN 14 // button for the hidden dance mode easter egg

// these track the current tilt angle after filtering
float rollAngle = 0;   // forward/back tilt
float pitchAngle = 0;  // left/right tilt
unsigned long lastFilterMicros = 0;

const float FILTER_ALPHA = 0.96; // how much to trust gyro vs accelerometer
const float GYRO_SENSITIVITY = 131.0; // from the MPU6050 datasheet, default range

// paste the rover's MAC address here (get it from the rover's serial monitor)
uint8_t receiverAddress[] = {0x00, 0x70, 0x07, 0x1A, 0x12, 0xA0};

// this is what gets sent over ESP-NOW to the rover
typedef struct struct_message {
  int direction; // 0=Stop 1=Fwd 2=Bwd 3=Left 4=Right 5=Dance
  int driveMode; // 1=slow 2=normal 3=fast
} struct_message;

struct_message myData;
esp_now_peer_info_t peerInfo;

bool mpuOk = false;

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.print("Glove MAC: ");
  Serial.println(WiFi.macAddress()); // need this to pair with the rover

  pinMode(DANCE_BTN, INPUT_PULLUP);

  // MPU6050 starts in sleep mode by default, so we have to wake it up
  // by writing 0 to register 0x6B (power management register)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  byte wakeError = Wire.endTransmission(true);

  if (wakeError != 0) {
    Serial.println("Couldn't find MPU6050 - check wiring");
    mpuOk = false;
  } else {
    Serial.println("MPU6050 is awake");
    mpuOk = true;
  }

  WiFi.mode(WIFI_STA); // ESP-NOW needs station mode, not access point

  // both boards need to be on the same WiFi channel or they won't find
  // each other - spent a while debugging this before I figured it out
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW failed to start");
    return;
  }
  Serial.println("ESP-NOW ready");

  memcpy(peerInfo.peer_addr, receiverAddress, 6);
  peerInfo.channel = 1;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Couldn't add rover as peer");
  } else {
    Serial.println("Rover added as peer");
  }
}

void loop() {
  bool readOk = true;

  // ask the MPU6050 for 14 bytes starting from register 0x3B - this
  // gives accelX,Y,Z, temperature, then gyroX,Y,Z all in one go
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  byte err = Wire.endTransmission(false);

  int16_t temp_unused, gyroZ_unused;

  if (err != 0) {
    readOk = false;
  } else {
    uint8_t bytesReceived = Wire.requestFrom(MPU_ADDR, 14, true);
    if (bytesReceived < 14) {
      readOk = false;
    } else {
      accelX = Wire.read() << 8 | Wire.read();
      accelY = Wire.read() << 8 | Wire.read();
      accelZ = Wire.read() << 8 | Wire.read();
      temp_unused = Wire.read() << 8 | Wire.read();
      gyroX = Wire.read() << 8 | Wire.read();
      gyroY = Wire.read() << 8 | Wire.read();
      gyroZ_unused = Wire.read() << 8 | Wire.read();
    }
  }

  // default to "stop" every loop, gesture logic below can change this
  myData.direction = 0;
  myData.driveMode = 2;

  if (!readOk) {
    Serial.println("I2C read failed, skipping this cycle");
  } else {
    // angle from accelerometer using basic trig (atan2 gives angle from
    // the gravity vector) - accurate but jumps around a lot on its own
    float accelRollDeg  = atan2((float)accelY, (float)accelZ) * 180.0 / PI;
    float accelPitchDeg = atan2((float)accelX, sqrt((float)accelY * accelY + (float)accelZ * accelZ)) * 180.0 / PI;

    // gyro gives rotation speed (deg/sec), divide by sensitivity value
    // from the datasheet to convert raw number into actual degrees/sec
    float gyroRollRate  = gyroX / GYRO_SENSITIVITY;
    float gyroPitchRate = gyroY / GYRO_SENSITIVITY;

    unsigned long nowMicros = micros();
    float dt = (lastFilterMicros == 0) ? 0 : (nowMicros - lastFilterMicros) / 1000000.0;
    lastFilterMicros = nowMicros;

    // the actual complementary filter - mostly trust gyro (96%) since
    // it's smooth, but blend in a bit of accelerometer (4%) each loop
    // so it slowly corrects back if the gyro has drifted
    rollAngle  = FILTER_ALPHA * (rollAngle + gyroRollRate * dt)   + (1 - FILTER_ALPHA) * accelRollDeg;
    pitchAngle = FILTER_ALPHA * (pitchAngle + gyroPitchRate * dt) + (1 - FILTER_ALPHA) * accelPitchDeg;
  }

  // button overrides everything else
  if (digitalRead(DANCE_BTN) == LOW) {
    myData.direction = 5;
    myData.driveMode = 3;
  }
  // these angle thresholds are just from testing on my own hand -
  // took some trial and error to land on numbers that felt natural
  else if (readOk) {
    if (rollAngle < -9) { // tilting forward
      myData.direction = 1;
      if (rollAngle >= -18)      myData.driveMode = 1;
      else if (rollAngle >= -33) myData.driveMode = 2;
      else                       myData.driveMode = 3;
    }
    else if (rollAngle > 9) { // tilting backward
      myData.direction = 2;
      if (rollAngle <= 18)       myData.driveMode = 1;
      else if (rollAngle <= 33)  myData.driveMode = 2;
      else                       myData.driveMode = 3;
    }
    else if (pitchAngle > 10) { // tilting left
      myData.direction = 3;
      if (pitchAngle <= 29)      myData.driveMode = 1;
      else                       myData.driveMode = 2; // capped, full speed turn felt too jerky
    }
    else if (pitchAngle < -10) { // tilting right
      myData.direction = 4;
      if (pitchAngle >= -29)     myData.driveMode = 1;
      else                       myData.driveMode = 2;
    }
  }

  // printing this while I was calibrating the thresholds above
  Serial.print("roll: "); Serial.print(rollAngle, 1);
  Serial.print("  pitch: "); Serial.print(pitchAngle, 1);
  Serial.print("  -> dir: "); Serial.print(myData.direction);
  Serial.print("  mode: "); Serial.println(myData.driveMode);

  esp_err_t result = esp_now_send(receiverAddress, (uint8_t *) &myData, sizeof(myData));
  if (result != ESP_OK) {
    Serial.println("send failed");
  }

  delay(50); // don't spam the radio, small delay between sends
}
