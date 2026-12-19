# UART contract

[Back to build](bringup.md)

The body uses Serial2 at **115200 baud, 8N1**. The dashboard uses UART1. Body TX17 goes to CAM RX13. CAM TX14 goes to body RX16. Both boards use 3.3 V logic and a shared ground.

Frames contain a dollar sign, ASCII payload, asterisk, two hexadecimal digits and LF. XOR the payload bytes only. For example, `$C,F*29` followed by LF requests forward motion. XOR is an error check, not authentication.

| Payload | Meaning |
|---|---|
| H | Heartbeat, sent by the visible dashboard every 400 ms when telemetry is fresh |
| C,F / C,B / C,L / C,R / C,S | Forward, reverse, left, right or stop in manual mode |
| M,AUTO / M,MANUAL | Select mode |
| V,150 | Set PWM speed, valid range 80–255 |
| X | Stop and return to manual |
| E / A | Latch emergency stop / rearm into manual |
| Z | Reset the estimated map |

### Read a status packet

The body sends a framed JSON object roughly every 250 ms. Example fields below are illustrative.

```json
{"mode":"MANUAL","estop":false,"fd":32.0,"rd":-1.0,"sa":90,"spd":150}
```

- `fd` and `rd` are front and rear distances in centimetres. A value of −1 means unavailable.
- `sa` is the servo angle. `t` and `hu` are DHT readings. Check `dht` before displaying them.
- `x`, `y` and `h` estimate position and heading from commanded motion. The camera dashboard exposes the raw packet through `/status`.
- `lg` and `lb` count accepted and rejected packets on the body.

The browser sends hold commands every 180 ms. The CAM requests a normal stop on stale telemetry or missed browser heartbeats. Independently, the body has a 550 ms manual timeout and a 2 s UART watchdog once linked. Link recovery is automatic. An explicit E-stop stays latched until rearmed.

The offline Python tests are a reference encoder and source checks. They do not execute the ESP32 firmware.
