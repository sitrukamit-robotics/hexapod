# Hexapod Walking Robot

An 18-servo, six-legged walking robot that I designed in Fusion 360, 3D-printed, wired and programmed from scratch. It walks in three gaits, strafes in any direction, and leans, tilts and twists its body. I drive it with a two-stick wireless remote that I also built.

![Hexapod walking](media/hexapod_walking.gif)

<p>
  <img src="media/1797315885724_image.png" width="49%" alt="Hexapod, angled view">
  <img src="media/1797315897631_image.png" width="49%" alt="Hexapod, top view">
</p>

## Specs

| | |
| --- | --- |
| Legs / DOF | 6 legs × 3 joints (coxa, femur, tibia) = 18 DOF |
| Actuators | 18 × MG996R metal-gear servos |
| Controller | ESP32-C3 Super Mini |
| Servo drivers | 2 × PCA9685 on one I2C bus (0x40, 0x41) |
| Power | Li-ion battery + buck converter / UBEC for logic |
| Leg segments | coxa 24 mm · femur 60 mm · tibia 135.6 mm |
| Mass | 1.76 kg with battery |
| Chassis load test | held 31.4 lb (14.2 kg) |
| Remote | second ESP32-C3, ESP-NOW, 33 packets/s |

## Features

- **3-DOF inverse kinematics.** Closed-form solver per leg, with reach clamping and angles measured relative to a tuned stand pose.
- **Three gaits.** Tripod (fast), ripple (4 feet down) and wave (5 feet down, most stable).
- **Omnidirectional walking.** Forward, back, strafe, turn, or any mix of them.
- **Stride planner.** Shortens and shifts each leg's stride so the diagonal legs never run out of reach.
- **No foot slip when steering.** Planted feet follow a frozen path; only swinging feet follow new stick input.
- **Body posing.** Roll and pitch up to 12°, or twist up to 12° with all feet planted.
- **Teachable step shape.** Record swing keyframes on one leg over serial; every leg replays them through a Catmull-Rom spline.
- **Live tuning.** About 40 serial commands for gait, trims and calibration, plus `dump` to print settings as code.
- **Fail-safes.** Stops if the remote goes quiet for 600 ms; hold-to-stop button on the remote.

## Repo layout

```
firmware/   robot sketch (hexapod_espnow_10.ino) and remote sketch (remote_two_sticks.ino)
cad/        STL files for every printed part
media/      photos and walking clip
```

## Remote controls

| Input | Action |
| --- | --- |
| Left stick | Walk forward / back, strafe |
| Right stick | Pitch the body; lean or twist |
| Right stick click | Switch lean / twist |
| Left stick hold (0.5 s) | Emergency stop |

## Build notes

1. Print the parts in `cad/` (mirror the femur and holders for the other side).
2. Wire both PCA9685 boards to the ESP32-C3 (SDA GPIO21, SCL GPIO20). Board 0x40 drives legs 1–3 and board 0x41 drives legs 4–6.
3. Flash `hexapod_espnow_10.ino` to the robot and `remote_two_sticks.ino` to the remote. Each sketch needs to sit in a folder with the same name for the Arduino IDE.
4. Calibrate the servos and stand pose over Serial (115200, newline), then walk with the remote or the `walk` / `move` commands.

Libraries: Adafruit PWM Servo Driver, ESP32 Arduino core (WiFi, ESP-NOW).

## Next steps

- ROS 2 port and Gazebo simulation
- IMU and foot-contact sensors for rough terrain
- High-stand mode and gait switching from the remote

---

Built by Amit Sitruk, mechanical engineering student at San Diego Miramar College.
