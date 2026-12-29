# Line follower robot

An Arduino robot that follows a black line on a white surface, with 16 sensors, PID control and a maze mode. The code has detailed comments, so it can also be used to learn how a line follower works.

## What is here

| Sketch | What it does |
| --- | --- |
| [Main code](16%20Array/Main%20code%20for%20LFR/sketch_sep24a/sketch_sep24a.ino) | The full robot: menu, calibration, line following and maze |
| [Motor test](16%20Array/Motor%20test/sketch_sep24a/sketch_sep24a.ino) | Runs both motors for 2 seconds, then stops for 1 |
| [Sensor test](16%20Array/16%20array%20Sensor%20test/sketch_sep24b/sketch_sep24b.ino) | Prints all 16 readings to the Serial Monitor |

## How it works

1. **Read.** A multiplexer passes the 16 sensors to one analog pin, one after another.
2. **Scale.** Calibration stores the darkest and lightest value of each sensor. Every reading then becomes a number from 0 (white) to 100 (black).
3. **Find the line.** A weighted average of the 16 numbers says how far the line is from the middle.
4. **Steer.** PID control turns that error into a speed for each wheel. On sharp bends it steers harder and slows down.

In maze mode the robot turns left whenever it can and records each turn, so a second run can repeat them. It checks twice before it treats a missing line as a dead end.

## Parts and pins

Written for an Arduino Nano or Uno.

| Part | Pins |
| --- | --- |
| 16 line sensors through a multiplexer | S0 to S3: 3, 4, 5, 6. Signal: A0 |
| Left motor | AIN1 12, AIN2 11, PWMA 10 |
| Right motor | BIN1 7, BIN2 8, PWMB 9 |
| SSD1306 screen, 128 x 64, I2C address 0x3C | SDA A4, SCL A5 |
| Buttons, connected to GND | Up A2, Down A1, Select A3, Back 2 |

## How to use it

1. In the Arduino IDE, install **SSD1306Ascii** and **ezButton**.
2. Upload the motor test, then the sensor test, to check the wiring.
3. Upload the main code, put the robot on the line and choose **Calibrate**.
4. Tune the PID and speed values from the menu, then choose **Start Run**.

If the left wheel turns backwards, swap `HIGH` and `LOW` in `leftMotorForward()` and `leftMotorBackward()`. The motor test and the main code drive the left motor in opposite directions, so one of them will need this.

The version used at a competition is in [react-2026-line-follower](https://github.com/Srabonchakraborty/react-2026-line-follower).
