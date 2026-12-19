<div align="center">

# TerraScout · ESP32 Inspection Rover

**Four wheels · Two ESP32 boards · One UART link**

[![Firmware](https://github.com/Hari-Priyan08/TerraScout-ESP32/actions/workflows/firmware.yml/badge.svg)](https://github.com/Hari-Priyan08/TerraScout-ESP32/actions/workflows/firmware.yml)
![UART](https://img.shields.io/badge/UART-115200%208N1-146858)
![Platform](https://img.shields.io/badge/Arduino_ESP32-3.3.12-124673)

[Watch the two-minute demo](media/demo.mp4) · [Dashboard](#rover-control-in-action) · [Build log](media/) · [Wiring and setup](docs/bringup.md) · [UART protocol](docs/uart.md)

<img src="media/front.webp" width="100%" alt="The prototype with an ESP32-CAM below the front ultrasonic head">

</div>

I designed and built this four-wheel rover from the chassis up. I wired the motor driver and sensors, linked the two boards over UART and built a browser dashboard so I could drive by camera and check clearances under a workbench. The **ESP32 DevKit** makes movement decisions locally. The **ESP32-CAM** serves the controls and camera view. This keeps camera work off the motor controller and leaves the body in charge of stopping.

## See the prototype

| [Servo sweep · 5 seconds](media/sweep.mp4) | [Chassis walkaround · 9 seconds](media/bench.mp4) | [Dashboard trial · 2 minutes](media/demo.mp4) |
|:---:|:---:|:---:|
| [![Front sensor](media/scan.webp)](media/sweep.mp4) | [![Drive and power](media/drive.webp)](media/bench.mp4) | [![Completed rover](media/hero.webp)](media/demo.mp4) |

## Rover Control in action

These frames come from [my two-minute test drive](media/demo.mp4). Select a frame for the full view.

| 00:17 · Automatic drive | 00:21 · Camera and lighting |
|:---:|:---:|
| [![Auto mode reports a clear path and a rear sensor warning](media/ui-auto.png)](media/ui-auto.png) | [![Camera resolution, quality, flash and emergency stop](media/ui-camera.png)](media/ui-camera.png) |
| **00:49 · Manual drive** | **01:34 · Live telemetry** |
| [![Directional controls and motor speed](media/ui-drive.png)](media/ui-drive.png) | [![Front and rear distance, servo, motion, temperature and humidity](media/ui-sensors.png)](media/ui-sensors.png) |

I designed the dashboard so I could see **why the rover moved or stopped**. At 00:17 the front is clear, but the rear sensor reports an error. At 01:25 the rear reading is still marked invalid. By 01:34 it reads **7.6 cm** while the front reads **22.5 cm**. Showing that distinction helps me decide when to check behind the chassis.

- **Drive** — Switch between Auto and Manual, steer with the direction pad or keyboard, adjust PWM speed and press Space for an emergency stop.
- **Camera** — Pause the feed, select 160×120, 320×240 or 640×480, adjust image quality and set flash brightness.
- **Navigation** — Check the [servo scan panel at 01:25](media/ui-scan.png) and the [estimated path at 01:41](media/ui-map.png). The map plots motion estimates and obstacle markers. Wheel slip can shift the plotted position.

The [Field Console in this repository](firmware/CamDashboard/dashboard.h) has a simpler layout with 320×240 snapshots, hold-to-drive controls, speed, Auto, Manual, emergency stop, rearm and telemetry. The keyboard shortcuts, camera settings and map above are features of the filmed interface.

## Inside the rover

```mermaid
flowchart TD
    UI["Phone or laptop"] <-->|"Local Wi-Fi"| CAM["ESP32-CAM · Dashboard and snapshots"]
    CAM -->|"Commands and heartbeat"| MCU["ESP32 DevKit · RoverBrain"]
    MCU -->|"Telemetry every 250 ms"| CAM
    MCU -->|"PWM and direction"| DRV["L298N · Four motors"]
    SONAR["HC-SR04 on SG90"] --> MCU
    MCU -->|"Scan angle"| SONAR
    REAR["VL53L0X and DHT11"] --> MCU
```

| Board | Source | What it does |
|---|---|---|
| Body · ESP32 DevKit | [RoverBrain.ino](firmware/RoverBrain/RoverBrain.ino) | Reads sensors, checks front clearance, scans for a turn, controls the wheels and reports telemetry. |
| Vision and controls · ESP32-CAM | [CamDashboard.ino](firmware/CamDashboard/CamDashboard.ino) · [Control panel](firmware/CamDashboard/dashboard.h) | Creates the local network, serves RGB565 frames converted to JPEG, forwards commands and displays telemetry. |

**Motion control** — In manual mode, hold a direction to move. In auto mode, the body checks the path ahead and uses a servo scan when blocked. The front threshold is 20 cm. Reverse has **no automatic rear stop**. The rear sensor reports distance only.

## Inspection MVP

The first use case is a supervised check of a low, dry indoor space. Place a numbered card under a bench and a box in the approach lane. Drive up to the box, check the front reading, stop, steer around it and read the card from the dashboard. Record the closest clearance, whether the target was legible and whether each stop command worked.

| Where to try it | What to demonstrate | What still needs testing |
|---|---|---|
| Electronics lab | Inspect cable labels below a table | Lighting, frame delay and readability |
| Mock warehouse aisle | Detect a temporary obstruction and choose a turn | Narrow turns, wheel slip and repeatability |
| Embedded systems classroom | Interrupt UART with wheels lifted and observe the watchdog | Time from last valid packet to motor stop |

Keep the rover in sight. The estimated path can drift, and the proximity sensors leave blind spots. The prototype has no certified stopping distance or independent hardware emergency stop.

## Reproduce the build

1. Review the [pin table and bench sequence](docs/bringup.md) before connecting motor power.
2. Compile the two [firmware](firmware/) folders separately. Connect the crossed UART lines and common ground.
3. Join **RoverControl**, open the IP printed by the camera board and verify fresh telemetry while stationary.
4. Run `python tests/test_protocol.py -v` to check the reference frames and pin contract.

### Verification record

| Check | Result |
|---|---|
| [ESP32 DevKit build](https://github.com/Hari-Priyan08/TerraScout-ESP32/actions/runs/50470991549) | Passed · 341,591 bytes of flash |
| [ESP32-CAM build](https://github.com/Hari-Priyan08/TerraScout-ESP32/actions/runs/50470991549) | Passed · 1,040,709 bytes of flash |
| [Offline checks](tests/test_protocol.py) | Four tests passed for framing, corruption, telemetry and pin declarations |
| Hardware checks for this firmware version | Pending camera, link-loss and motion checks |

Earlier [diagnostic and standalone sketches](archive/) are preserved separately. They use different wiring and startup settings.

Built by [Hari Priyan R](https://github.com/Hari-Priyan08) · Chennai Institute of Technology
