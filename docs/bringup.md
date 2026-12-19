# Wiring and bench checks

[Project](../README.md) · [UART frames](uart.md) · [Build photographs](../media/)

![Top view of the completed chassis](../media/layout.webp)

## Body wiring

| Connection | ESP32 DevKit GPIO | Notes |
|---|---|---|
| L298N IN1, IN2, IN3, IN4 | 25, 26, 27, 14 | Right pair on OUT1/2, left on OUT3/4 |
| L298N ENA, ENB | 32, 33 | Remove enable jumpers for PWM control |
| HC-SR04 trigger, echo | 5, 18 | The project uses a divider from Echo through 1 kΩ to GPIO18 and 2 kΩ from GPIO18 to ground. |
| SG90 signal | 23 | Centre 90°, right 30°, left 150° |
| VL53L0X SDA, SCL | 21, 22 | Rear telemetry only |
| DHT11 data | 4 | Temperature and humidity |
| RX2, TX2 | 16, 17 | Cross to CAM TX14, RX13 respectively |

Use a shared ground. Keep the motor supply disconnected during upload and initial tests. Verify the supply and logic levels for your own modules. The CAM pin map assumes an AI Thinker layout with PSRAM and no microSD interface. The camera uses GPIO13 and GPIO14 for UART.

## Build each board

Use Arduino IDE with Espressif ESP32 core **3.3.12**. The [CI workflow](../.github/workflows/firmware.yml) lists the exact build commands.

- **ESP32 Dev Module** — Open [RoverBrain](../firmware/RoverBrain/). Install ESP32Servo, Adafruit_VL53L0X 1.2.5, DHT sensor library, Adafruit Unified Sensor and Adafruit BusIO.
- **AI Thinker ESP32-CAM** — Open [CamDashboard](../firmware/CamDashboard/). Keep dashboard.h beside the sketch. It uses the camera and network libraries supplied by the core.
- Connect to the camera serial monitor at 115200 baud. It prints a new temporary AP password on each boot unless you define `ROVER_PASSWORD` as a quoted 8–63 character string in a private `secrets.h`. Keep that file out of Git.
- Join RoverControl from a single client. Open the printed IP address over HTTP. Use a current browser. This is a local prototype with no separate user authentication.

## Acceptance checklist

| Test | Expected observation |
|---|---|
| Power logic only | MANUAL, stopped. Boot E-stop is disabled in the original constants. |
| Move a target toward the stationary head | The front reading changes. A stale reading or distance at or below 20 cm blocks manual forward motion. |
| Inspect the camera frame | A fresh QVGA image appears. If blank, verify PSRAM, sensor support and pin map. The original sensor rejected direct JPEG capture. |
| Lift and secure the chassis before powering the driver | Briefly command each direction, then release. Check each wheel pair. |
| Stop sending manual commands | Manual drive expires after 550 ms, plus loop latency. |
| Interrupt the CAM-to-body UART line after a valid link | The body stops and selects manual after more than 2 s. A valid packet clears link loss. |
| Press emergency stop | Motion remains blocked until Rearm. Test this separately from a dropped link. |

Keep a physical power disconnect within reach. Do not rely on browser controls alone. Treat the archived recordings as prototype evidence, not as acceptance results for the rebuilt dashboard.
