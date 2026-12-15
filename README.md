# Hexapod Walking Robot

An 18-servo, six-legged walking robot that I designed in Fusion 360, 3D-printed, wired and programmed from scratch. It walks in three gaits, strafes in any direction, spins in place, and leans, tilts and twists its body. I drive it with a two-stick wireless remote that I also built.

<p>
  <img src="media/1797315885724_image.png" width="49%" alt="Hexapod, angled view">
  <img src="media/1797315897631_image.png" width="49%" alt="Hexapod, top view">
</p>

![Hexapod walking](

https://github.com/user-attachments/assets/3294d073-993f-4cf9-bdd8-72fc920465a1



)



## Specs

| | |
| --- | --- |
| Legs / DOF | 6 legs × 3 joints (coxa, femur, tibia) = 18 DOF |
| Actuators | 18 × MG996R metal-gear servos |
| Controller | ESP32-C3 Super Mini |
| Servo drivers | 2 × PCA9685 on one I2C bus (0x40, 0x41), 1000 µF cap on each |
| Battery | 2S 7.4 V, 3000 mAh, with a low-voltage alarm on the balance plug |
| Servo power | 2 × XL4016 buck converters at 6.0 V, one per servo board |
| Logic power | LM2596 buck converter at 5.0 V for the ESP32 |
| Power distribution | 12 AWG main cord into two WAGO 221-415 blocks, 18 AWG to each converter |
| Leg segments | coxa 24 mm · femur 60 mm · tibia 135.6 mm |
| Mass | 1.76 kg with battery |
| Chassis load test | held 31.4 lb (14.2 kg) |
| Remote | second ESP32-C3, two thumbsticks + speed knob, ESP-NOW at 33 packets/s |

## Wiring

Each servo board gets its own 6 V converter, so the two halves of the robot never share a supply and the logic stays isolated from servo current spikes.

![Wiring diagram](media/1797317374910_image.png)

## Features

- **3-DOF inverse kinematics.** Closed-form solver per leg, with reach clamping and angles measured relative to a tuned stand pose.
- **Three gaits.** Tripod (fast), ripple (4 feet down) and wave (5 feet down, most stable).
- **Omnidirectional walking.** Forward, back, strafe, spin in place, or any mix of them.
- **Stride planner.** Shortens and shifts each leg's stride so the diagonal legs never run out of reach.
- **No foot slip when steering.** Planted feet follow a frozen path; only swinging feet follow new stick input.
- **Body posing.** Roll and pitch up to 25°, or twist up to 30° with all feet planted.
- **Teachable step shape.** Record swing keyframes on one leg over serial; every leg replays them through a Catmull-Rom spline.
- **Live speed control.** A knob on the remote sets the step rate from 60 ms down to 15 ms per step.
- **Live tuning.** About 40 serial commands for gait, trims and calibration, plus `dump` to print settings as code.
- **Fail-safes.** Stops if the remote goes quiet for 600 ms; hold-to-stop button on the remote.

## Repo layout

```
firmware/   robot sketch (Final_walking_sketch_hexapod.ino) and remote sketch (Final_Hexapod_remote.ino)
cad/        STL files for every printed part
media/      photos, wiring diagram and walking clip
```

## Remote controls

| Input | Action |
| --- | --- |
| Left stick | Walk forward / back and strafe, or spin in place |
| Left stick click | Switch between walking and spinning |
| Left stick hold (0.5 s) | Emergency stop |
| Right stick | Pitch the body; lean or twist |
| Right stick click | Switch lean / twist |
| Speed knob | Turn clockwise to step faster |

## Build notes

1. Print the parts in `cad/` (mirror the femur and holders for the other side).
2. Wire the power and logic as in the diagram above. Set the XL4016s to 6.0 V and the LM2596 to 5.0 V before connecting anything.
3. Flash `Final_walking_sketch_hexapod.ino` to the robot and `Final_Hexapod_remote.ino` to the remote. Each sketch needs to sit in a folder with the same name for the Arduino IDE.
4. Calibrate the servos and stand pose over Serial (115200, newline), then walk with the remote or the `walk` / `move` commands.

Libraries: Adafruit PWM Servo Driver, ESP32 Arduino core (WiFi, ESP-NOW).

## Next steps

- ROS 2 port and Gazebo simulation
- IMU and foot-contact sensors for rough terrain
- Gait switching from the remote

---

Built by Amit Sitruk, mechanical engineering student at San Diego Miramar College.
