# Gesture-Controlled Rover 🤖🖐️

A hand-tilt controller that steers a rover in real time — no joystick, no app. Two ESP32 boards talk to each other over **ESP-NOW** for low-latency, router-free wireless control.

![Rover and sensor unit side by side](./assets/rover_and_sensor_side_by_side.jpg)

> **Current status:** the tilt sensor (MPU6050 + ESP32) is currently a breadboard module, powered over USB from a laptop — it's not mounted on a wearable glove yet. The wireless link to the rover (ESP-NOW) is already fully working; the glove itself is a planned next step. See [Future work](#future-work).

### Demo



https://github.com/user-attachments/assets/ef3ba426-954c-46db-8e09-0718415d1c18



## How it works

There are two ESP32s, each running its own sketch:

| Board | Role | File |
|---|---|---|
| **Sensor unit (transmitter)** | Reads tilt from an MPU6050 (accelerometer + gyroscope), decides a direction/speed, and sends it wirelessly. Currently breadboarded and USB-powered from a laptop. | [`glove_transmitter/glove_transmitter.ino`](./glove_transmitter/glove_transmitter.ino) |
| **Rover (receiver)** | Receives the command, checks obstacle sensors, and drives the motors | [`rover_receiver/rover_receiver.ino`](./rover_receiver/rover_receiver.ino) |

**Flow:** Tilt the MPU6050 → glove ESP32 turns that into a direction + speed → sends it over ESP-NOW → rover ESP32 receives it → checks it's safe to move → drives the motors accordingly.

![LCD showing live mode and sensor distances](./assets/lcd_live_readout.jpg)
*The onboard LCD showing live mode + ultrasonic distance readings during a test run.*

### Gestures (tilt directions)
- Tilt forward / backward → drive forward / backward (tilt harder = faster, in 3 speed tiers)
- Tilt left / right → turn left / right
- Button press → hidden "dance mode" (plays the Mario theme on a buzzer while twitching the motors)

## Hardware used

![Sensor unit close-up](./assets/sensor_unit_closeup.jpg)
*The MPU6050 sensor unit — currently breadboarded, USB-powered.*

- 2x ESP32 dev boards
- MPU6050 (accelerometer + gyroscope) — currently breadboarded, USB-powered from a laptop (not yet mounted to a glove)
- L298N motor driver + 4 DC motors (2 front, 2 back) — rover chassis
- 2x HC-SR04 ultrasonic sensors — front obstacle detection (left + right)
- 1x IR obstacle sensor — rear detection
- 16x2 I2C LCD — shows current mode + sensor distances
- Passive buzzer + 2N2222 transistor — dance mode sound, transistor used to amplify the buzzer output since the ESP32 pin alone couldn't drive it loud enough
- Push button — dance mode trigger
- Decoupling capacitor across the L298N's power input — smooths out voltage dips when the motors switch direction/speed

![Front ultrasonic sensors](./assets/front_ultrasonic_sensors.jpg)
*Front-facing view showing both HC-SR04 ultrasonic sensors mounted for obstacle detection.*

## Some of the trickier parts

- **Sensor fusion for tilt:** using the accelerometer alone was too jittery, so the glove code blends it with the gyroscope using a complementary filter — smooth short-term response from the gyro, corrected long-term by the accelerometer so it doesn't drift.
- **Ultrasonic sensor noise:** the HC-SR04s were unreliable at first — motor electrical noise (EMI) was corrupting individual readings and causing false obstacle triggers. Fixed this two ways: (1) taking 3 quick pings and using the median instead of a single reading, so one corrupted ping gets outvoted, and (2) an obstacle "memory lock" that needs 5 consecutive clear readings in a row before it trusts the path is open again, instead of unlocking on the first clear reading.
- **Voltage drop during direction changes:** switching motor direction/speed caused brief voltage sags that were resetting the ESP32. Added a decoupling capacitor across the L298N's power input to smooth this out, and disabled the ESP32's brownout detector in software (`soc/rtc_cntl_reg.h`) since it was tripping on dips that weren't actually dangerous to the board.

![Decoupling capacitor on the rover](./assets/decoupling_capacitor.jpg)
*The 2200µF decoupling capacitor added to smooth out voltage dips during motor direction changes.*
- **Fail-safe on signal loss:** if the rover stops hearing from the glove for 500ms (out of range, glove turned off, etc.), it force-stops instead of continuing on the last received command.
- **Evasive steering:** if only one side is blocked, the rover auto-steers away instead of just stopping dead.
- **Buzzer volume:** the ESP32 pin alone couldn't push enough current to make the buzzer audible, so a 2N2222 transistor is used as a simple switching amplifier between the pin and the buzzer.

## Wiring

![ESP32 wiring close-up](./assets/esp32_wiring_closeup.jpg)
*Close-up of the ESP32 wiring on the breadboard.*

**Sensor unit (MPU6050 → ESP32):** SDA → GPIO26, SCL → GPIO25, plus a push button on GPIO14 (INPUT_PULLUP). Currently breadboarded and powered over USB from a laptop.

**Rover (L298N → ESP32):** IN1–IN4 on GPIO27/14/25/26, ENA/ENB (PWM speed) on GPIO32/33. The 4 motors are wired in pairs (left front + left back share one L298N channel, right front + right back share the other), so the code only needs to drive 2 sides even though there are 4 motors. A decoupling capacitor sits across the L298N's power input to smooth out voltage dips when the motors change direction/speed. Ultrasonic sensors on GPIO4/18 (left) and GPIO12/13 (right), IR sensor on GPIO15, LCD over I2C. The buzzer is driven from GPIO5 through a 2N2222 transistor (acting as a switching amplifier) rather than straight off the pin, since the pin alone wasn't loud enough.

> Note: pin numbers overlap between the two boards (e.g. GPIO14, 25, 26 are used on both) since they're two completely separate ESP32s — just don't mix up which pin list belongs to which board.

## Setup

1. Install the Arduino IDE and add ESP32 board support.
2. Install the `LiquidCrystal_I2C` library (for the rover's LCD).
3. Flash `rover_receiver.ino` to the rover's ESP32 first, open the Serial Monitor, and note the MAC address it prints.
4. Paste that MAC address into `receiverAddress[]` near the top of `glove_transmitter.ino`.
5. Flash `glove_transmitter.ino` to the glove's ESP32.
6. Power both boards, tilt the sensor unit, and the rover should respond within a few tens of milliseconds.

## Build process

![Soldering setup](./assets/soldering_setup.jpg)
*Soldering station and tools used while assembling the sensor unit — wiring, connections, and calibration were all done by hand.*

![Full build, top-down view](./assets/full_build_top.jpg)
*Full rover build, top-down view.*

### Bonus: hidden dance mode 🕺

There's an easter egg — holding the button on the sensor unit triggers a dance routine that plays the Mario theme through the buzzer while twitching the motors.



https://github.com/user-attachments/assets/09b05a68-142e-43a3-a9a1-0ed44f4364a0



## Future work

- Mount the MPU6050 + ESP32 sensor unit onto an actual glove, with a small battery so it's fully wireless and hand-worn instead of USB-tethered to a laptop.
- Possibly swap the push button for something glove-friendly (e.g. a fingertip-mounted switch).
- Fix blind spots in obstacle detection — right now only front-left, front-right, and rear are covered, so there's no direct sensing on the sides. Looking at adding side-facing sensors or a rotating/wider-coverage sensor setup.
- Make the whole thing more interactive — ideas include more gesture types (not just tilt), audio/visual feedback for what gesture was detected, and maybe a companion display or app to show live sensor + status data instead of only the onboard LCD.

## Notes

This was built as a personal embedded systems project to get hands-on with ESP-NOW, sensor fusion, and real-time control beyond what's covered in coursework. I used AI assistance (Claude and Gemini) along the way for debugging, structuring the obstacle-avoidance logic, and cleaning up this documentation — the hardware design, wiring, calibration, and testing were done by hand through a lot of trial and error.

## Author

Shreyas RG — EEE student, National Institute of Technology Warangal.
