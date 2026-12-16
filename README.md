# Self Balancing Robot

Howdy!

My name is Pranav Sundar. This repo is our final project for MXET 375 (Applied Dynamic Systems) at Texas A&M, Fall 2026: a two-wheeled robot that keeps itself upright using an Arduino Uno, an MPU6050 IMU and a PID controller.
If you have any questions, don't hesitate to reach out!

[![Self balancing robot demo](Demo/demo.gif)](Demo/SelfBalancingRobotDemo.mp4?raw=true)

Full demo video (about a minute): [Demo/SelfBalancingRobotDemo.mp4](Demo/SelfBalancingRobotDemo.mp4?raw=true)

## Team

- **Pranav Sundar**: CAD and parts
- **Pablo Hernandez**: electrical
- **Dhruv Bhambani**: software

## Repo contents

| File | What it is |
| --- | --- |
| `balance_robot_final.ino` | Arduino sketch that runs on the robot |
| `WiringDiagram.jpg` | Full wiring diagram |
| `Build_Sheet.pdf` | Bill of materials, print settings, wiring table and assembly steps |
| `CADFiles/` | Full CAD assembly (STEP), assembly render and the STL files for the 3D-printed frame |
| `SimulinkModels/` | MATLAB/Simulink model of the robot (see [Simulink models](#simulink-models)) |
| `Demo/SelfBalancingRobotDemo.mp4` | Hardware demo video |
| `Demo/demo.gif` | Short clip used above |

## Hardware

| Part | Notes |
| --- | --- |
| Arduino Uno R3 | Runs the 200 Hz control loop |
| MPU6050 (GY-521) | Accelerometer + gyro over I2C. The INT pin is not used |
| L298N dual H-bridge | ENA/ENB jumpers removed so the Uno controls speed with PWM. 5V-EN jumper left on |
| 2x 12 V gear motors with Hall encoders (25GA-370 type) + 65 mm wheels | Encoder A/B channels go to the Uno |
| 3x 18650 Li-ion cells in a series holder | 11.1 V nominal, 12.6 V full |
| Rocker switch | Main power switch |
| 3D-printed frame | Two plates and four spacer tubes, glued together |

The full bill of materials is in [`Build_Sheet.pdf`](Build_Sheet.pdf).

## CAD and 3D printing

![CAD assembly render](CADFiles/CAD_Assembly_Render.png)

The full assembly is in `CADFiles/Self_Balancing_Robot_Assembly.step`. The printed frame is three STL files:

| File | Qty | Print orientation |
| --- | --- | --- |
| `Bottom_Plate_x1.stl` | 1 | Flat |
| `Top_Plate_x1.stl` | 1 | Flat |
| `Spacer_Tube_x4.stl` | 4 | Standing upright |

**Print settings:** PETG or PLA+, 0.2 mm layers, 4 walls, 30-40% infill, no supports.

**Key dimensions:** the plates are 144 x 100 x 4 mm, and the spacer tubes are 80 mm tall with a 9 mm OD. The wheel centers are 174 mm apart. The motors, wheels and L298N sit on the bottom plate. The Uno, MPU6050 and battery are mounted on the top plate, with the battery underneath it. The IMU sits 103.5 mm above the wheel axle. Step-by-step assembly is in the build sheet.

## Wiring

![Wiring diagram](WiringDiagram.jpg)

**Power**

| From | To |
| --- | --- |
| Battery + | Rocker switch, then L298N 12V and Arduino VIN |
| Battery - | L298N GND and Arduino GND (common ground) |

**Motor driver (L298N to Arduino)**

| L298N | Arduino |
| --- | --- |
| ENA | D5 (PWM) |
| IN1 | D7 |
| IN2 | D8 |
| IN3 | D9 |
| IN4 | D10 |
| ENB | D6 (PWM) |
| OUT1 / OUT2 | Left motor M1 / M2 |
| OUT3 / OUT4 | Right motor M1 / M2 |

**Encoders**

| Motor pin | Left motor | Right motor |
| --- | --- | --- |
| A | D2 (interrupt) | D3 (interrupt) |
| B | D4 | D11 |
| VCC | 5V | 5V |
| G | GND | GND |

**MPU6050**

| MPU6050 | Arduino |
| --- | --- |
| VCC | 3.3V |
| GND | GND |
| SCL | A5 |
| SDA | A4 |

## How it works

1. **Tilt estimate.** Every 5 ms the Uno reads the raw accelerometer and gyro from the MPU6050 and blends them with a complementary filter (98% integrated gyro, 2% accelerometer angle). The gyro is smooth but drifts; the accelerometer is noisy but doesn't drift, so together they give a clean angle. The gyro bias is measured at startup from 500 samples.
2. **Balance PID.** The controller pushes the wheels toward the direction of the lean:
   `output = Kp * error + Ki * integral(error) + Kd * gyroRate`.
   The D term uses the gyro rate directly instead of differentiating the angle, which keeps it from getting noisy. The integral is clamped so it can't wind up.
3. **Speed loop (optional).** Every 50 ms the wheel encoders are read and the speed is low-pass filtered. With `Ks` above 0, the target angle leans slightly against the rolling direction (limited to ±6°) so the robot doesn't slowly drift away. It is off (`Ks = 0`) in the final code.
4. **Motor output.** A minimum PWM of 30 is added to beat the motors' deadband, and the output is capped at 230. Per-motor factors are available if one motor is stronger than the other.
5. **Safety.** If the lean passes 40° the motors cut out. Stand the robot back up to within 3° of its balance point and it starts balancing again. If the IMU stops responding, the motors are turned off.

## Running it

1. Open `balance_robot_final.ino` in the Arduino IDE. No extra libraries are needed, only the built-in `Wire.h`. (The IDE will offer to put the sketch in a folder with the same name; say yes.)
2. Check the setup constants near the top of the sketch for your build: `LEFT_MOTOR_DIR`, `RIGHT_MOTOR_DIR`, `LEFT_ENC_DIR`, `RIGHT_ENC_DIR`, `USE_TILT_X` and `ANGLE_SIGN`. The values in the file match our robot.
3. Upload to the Uno and open the Serial Monitor at **115200 baud** with the line ending set to **Newline**.
4. Keep the robot still while the gyro calibrates (it can be lying down). Then stand it upright; the motors kick in once it is within 3° of its balance point.

## Live tuning over serial

Type a command in the Serial Monitor and press Enter:

| Command | What it does |
| --- | --- |
| `?` | Show current settings |
| `v` | Toggle the live angle / motor printout |
| `z` | Hold the robot at its balance point, then type `z` to save it as zero |
| `p40` | Set Kp to 40 |
| `i150` | Set Ki to 150 |
| `d1.5` | Set Kd to 1.5 |
| `o-2.5` | Set the angle offset by hand |
| `s0.05` | Set the speed-loop gain (0 = off) |

Values typed this way reset when the Arduino restarts, so write good ones back into the sketch. Our final gains were **Kp = 60, Ki = 80, Kd = 1.5, Ks = 0**. A good order to tune in is Kp first, then Kd to stop the wobble, then Ki for slow drift, and Ks last.

## Simulink models

The `SimulinkModels/` folder has the MATLAB/Simulink side of the project (saved in R2025a).

| File | What it is |
| --- | --- |
| `robot_params.m` | Physical parameters (masses, COM heights from the CAD, wheel radius, motor constants), the linearized state-space model, the cascade PID gains and the test conditions |
| `balance_robot_pid.slx` | Closed-loop balance simulation: nonlinear robot plant, outer wheel-speed PI that sets the tilt reference, inner tilt PID (P+I on the IMU angle, D on the gyro rate), sensor sampling, a one-sample compute delay, the L298N duty limit and a push disturbance |
| `motor_step_model.slx` | DC motor + wheel model with deadband and back EMF, driven by a PWM ramp and step profile |
| `swing_model.slx` | The robot body swinging freely as a pendulum, released from 20° |
| `estimation_defaults.m` | Inputs for the motor step and swing models (PWM profile, release angle, joint damping) |

To run one, keep all five files in the same folder and open the `.slx`. Each model loads `robot_params.m` (plus `estimation_defaults.m` for the motor and swing models) automatically when it opens. Parameters marked `(EST)` in `robot_params.m` are estimates. The sim gains are in volts per radian, so they don't map one-to-one onto the Arduino gains.

## Credits

The control structure (PID on tilt angle, minimum motor speed, per-motor speed factors) is based on ideas from a self-balancing robot project on Hackster.io, rewritten for this wiring: no external libraries, and a complementary filter instead of the MPU6050's DMP interrupt.
