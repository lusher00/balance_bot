# Hardware

[← back to README](../README.md)

| Component | Part |
|-----------|------|
| Controller | BeagleBone Blue |
| IMU | Onboard MPU-9250 via custom DMP driver |
| Motor driver | RoboClaw (packet serial, `/dev/ttyO1` at 460800 baud) |
| Motors | RS-555 with 5.2:1 planetary gearbox |
| Encoders | Quadrature, 145.1 PPR, ~2.54 mm per wheel tick (enc_pos is L+R summed: 1.27 mm per unit) |
| Wheels | BaneBots 4-5/8" (117.475 mm) |
| RC Receiver | FrSky R-XSR (SBUS) |
| Transmitter | Jumper T16 (OpenTX) |
| Vision coprocessor | Raspberry Pi 5 + Hailo-8L NPU |

### SBUS Wiring

The R-XSR outputs inverted SBUS (115200 baud, 8E2, active-low). An NPN transistor (2N3904) with 10kΩ pull-up re-inverts the signal before the BeagleBone UART RX pin.

```
R-XSR SBUS → 2N3904 base (10kΩ) → BeagleBone P9.26 (UART1 RX)
R-XSR 5V/GND → BeagleBone 5V / GND
```

### RC Channel Mapping (AETR / OpenTX)

Drive and turn channels are **configurable at runtime** from the dashboard's RC
tab and persisted to `robot.conf`; the table below is only the default.

| Channel | Switch | Function |
|---------|--------|----------|
| CH1 Ail | Right stick X | Yaw / turn (default `turn_channel`) |
| CH2 Ele | Right stick Y | Forward / back (default `drive_channel`) |
| CH5 SA | 3-pos | Arm / Disarm |
| CH6 SB | 3-pos | Kill switch |
| CH10 SD | 3-pos | Speed mode (slow/normal/sport) |

Drive is held at zero until the drive channel has been seen near centre once, so
a transmitter left out of trim cannot command movement the instant it links.
