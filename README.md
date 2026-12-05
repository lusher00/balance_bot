# balance_bot

A self-balancing two-wheeled robot on a BeagleBone Blue. Flown from an FrSky SBUS
transmitter, with live telemetry, tuning and tune analysis in a browser-based
dashboard over WebSocket.

![Platform](https://img.shields.io/badge/platform-BeagleBone%20Blue-blue)
![Language](https://img.shields.io/badge/language-C-lightgrey)
![License](https://img.shields.io/badge/license-PolyForm%20Noncommercial%201.0.0-blue)

---

## Documentation

Start with the row that matches what you're doing.

| I want to… | Read |
| --- | --- |
| Set up a new board from scratch | [Setup guide](docs/setup-guide.md) |
| Build, install, start or stop it | [Building and running](docs/build-and-run.md) |
| Open the dashboard, from home or away | [Web dashboard](docs/dashboard.md) · [Remote access (Tailscale)](docs/remote-access.md) |
| Look up wiring, parts or RC channels | [Hardware](docs/hardware.md) |
| Change a setting in `robot.conf` | [Configuration](docs/configuration.md) · [board calibration](config/machine/README.md) |
| Understand the code and processes | [Architecture](docs/architecture.md) (incl. IPC command reference) |
| Use the kick, yaw source, trim or tune analysis | [Control features and tuning aids](docs/control.md) |
| Let the Pi's tracker drive the bot | [Pi drive](docs/pi-drive.md) |
| Avoid something that's bitten before | [Findings and gotchas](docs/gotchas.md) |
| See what tuning has tried and found | [Tuning log](docs/tuning-log.md) |
| See the dashboard to-do list | [Dashboard backlog](docs/dashboard-backlog.md) |
| Read old session handoffs | [2026-09-19](docs/history/handoff-2026-09-19.md) · [2026-09-21](docs/history/handoff-2026-09-21.md) |

### Where things run

| Device | Address (home) | Tailscale | Ports |
| --- | --- | --- | --- |
| BeagleBone Blue `boneblue-0` | `192.168.1.142` / `boneblue-0.local` | `boneblue-0` | 8888 dashboard · 8675 WebSocket · 3141 bridge status |
| Raspberry Pi 5 `rp5-ubuntu` | `192.168.1.126` / `rp5-ubuntu.local` | the Pi's 100.x IP | 8080 tracker HUD + video · 8081 lidar · 8082 SLAM map |

The Pi and Bone are also linked over USB (`192.168.7.1` ↔ `192.168.7.2`) for robot-link.
The Pi side is documented in the [hailo-tracker](https://github.com/lusher00/hailo-tracker) repo.

---

## Features

- **Cascade control** — pitch (angle, PID), yaw (heading, PID), position hold (encoder-based, zone-scheduled — not a PID)
- **SBUS input** — FrSky R-XSR receiver via BeagleBone UART with custom 115200 baud driver and signal inverter circuit
- **Xbox controller input** — hot-plug via `/dev/input/js0`
- **Pi drive (cat following)** — the Raspberry Pi 5's hailo-tracker follows a target (cat, then dog, then any animal) and proposes drive commands over robot-link on the USB network; the dashboard's **Pi Drive** gate lets them in, any stick input overrides them, and the robot always balances (see [Pi drive](docs/pi-drive.md#pi-drive))
- **Web dashboard** — telemetry, live tuning, graphs, RC channel mapping, pose/position controls and tune analysis, served from the BBB
- **Tune analysis** — every recording scored for trim, ringing, saturation and station-keeping, in the browser and from the CLI
- **Live ncurses display** — SBUS channels, PID state, encoders, IMU, motors, system status
- **IPC bridge** — Unix domain socket (`/tmp/balance_bot.sock`) to Node.js WebSocket server
- **RoboClaw motor driver** — packet serial, duty/velocity/velocity+accel modes, hardware e-stop on GPIO1_25 (resolved at runtime, not hardcoded)
- **Motor current sensing and limiting** — per-motor current read back at 20 Hz with a running peak, and a hardware current limit enforced by the RoboClaw itself (see [Current limiting](docs/configuration.md#current-limiting))
- **Motion gate** — one choke point in `motor_hal_set_both()`: no drive command reaches the RoboClaw unless armed, in bounds and the IMU is live; otherwise it coasts (see [Motion gate](docs/configuration.md#motion-gate))
- **Always-on 100 Hz history** — every control tick kept in a RAM ring on the bot, downloadable after the fact (see [100 Hz history ring](docs/dashboard.md#100-hz-history-ring))
- **Systemd integration** — `make install` deploys and manages the services; unit files are only reinstalled when they actually change

## License

[PolyForm Noncommercial License 1.0.0](https://polyformproject.org/licenses/noncommercial/1.0.0/) — free to use, study,
modify and share for any noncommercial purpose. Commercial use requires a
separate license; contact ryan.lush@gmail.com. Full text in
[`LICENSE`](LICENSE).

Third-party code keeps its own license: `src/roboclaw.c` / `include/roboclaw.h`
(Mozilla Public License 2.0, Bartosz Meglicki) and `include/dmpKey.h` /
`include/dmpmap.h` (InvenSense Corporation). `src/dmp_firmware.c` /
`include/dmp_firmware.h` are a generated InvenSense DMP firmware blob, not
original source, and are noted as such in the files themselves.
