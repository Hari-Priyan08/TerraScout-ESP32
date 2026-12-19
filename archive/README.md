# Earlier builds

For the connected rover, use [the two current targets](../firmware/). These are separate experiments recovered from the September and October sketches. Do not flash them as a pair.

| Sketch | Purpose | Difference |
|---|---|---|
| [RoverControl](RoverControl/) | Sensor diagnostics | Servo on GPIO19 |
| [Direction test](Rover_4Motor_Direction_Test/) | Repeating wheel sequence | Uses enable jumpers and moves automatically |
| [Servo and motor test](Rover_AUTO_Servo_4Motor_Test/) | Autonomous scan trial | PWM drive, GPIO23 servo |
| [Standalone control](RoverControl_AUTO_FIXED/) | Earlier single-board web UI | Boots into AUTO with a GPIO19 servo and BMP280 |
| [Standalone camera](RoverCam_CLEAN_NO_ASYNC/) | Native JPEG streaming | Requires JPEG-capable sensor |

The two Wi-Fi sketches require a local secrets.h defining ROVER_AP_PASSWORD as a quoted string. No passwords are included. Keep the wheels clear and driver power off while checking a sketch. Only the current pair is built by CI.
