# balance_bot

A self-balancing two-wheeled robot on a BeagleBone Blue. It holds itself upright with
a 100 Hz cascade controller, drives from an RC transmitter, an Xbox controller or a
Raspberry Pi 5 that follows the cat, and is tuned live from a browser dashboard.

![Platform](https://img.shields.io/badge/platform-BeagleBone%20Blue-blue)
![Language](https://img.shields.io/badge/language-C-lightgrey)
![License](https://img.shields.io/badge/license-PolyForm%20Noncommercial%201.0.0-blue)

<!-- Add a photo of the robot here once one is in the repo, for example:
<p align="center"><img src="docs/images/bbot.jpg" width="420" alt="The robot"></p>
-->

![The bot HUD's Control tab: live pitch, position and yaw loops, the Pi Drive gate, and both cameras with the tracker's detections](docs/images/hud-control.jpg)
<sub>The bot HUD (BBotHUD) served by the Bone, Control tab: the three control loops, the Pi Drive gate, drive mode, RoboClaw mode, and the Pi's two camera feeds with detections and the lidar line drawn on them.</sub>

---

## How it fits together

Two computers ride on the robot. The **BeagleBone Blue** ("the Bone") does the
balancing and owns the motors. The **Raspberry Pi 5** with a Hailo-8L NPU does the
seeing: two cameras, object detection, a 360° lidar, SLAM and wander. The Pi can only
*suggest* where to drive; the Bone always decides.

```mermaid
flowchart LR
    subgraph inputs["Drivers"]
        TX["Jumper T16 transmitter"] -->|"2.4 GHz"| RX["FrSky R-XSR<br/>SBUS receiver"]
        XB["Xbox controller"]
    end

    subgraph bone["BeagleBone Blue · boneblue-0"]
        BB["balance_bot (C)<br/>100 Hz control loop"]
        NODE["server.js (Node)<br/>WebSocket :8675"]
        WEB["bot HUD :8888"]
        BB <-->|"Unix socket<br/>/tmp/balance_bot.sock"| NODE
        NODE --- WEB
        RLB["robot-link-boned"] -->|"drive commands<br/>same socket"| BB
    end

    subgraph pi["Raspberry Pi 5 · rp5-ubuntu"]
        HT["hailo-tracker<br/>cameras · Hailo-8L · lidar<br/>follow · SLAM · wander"]
        THUD["tracker HUD :8080"]
        HT --- THUD
    end

    RX -->|"inverted SBUS<br/>via 2N3904"| BB
    XB -->|"/dev/input/js0"| BB
    IMU["MPU-9250 IMU<br/>(on board)"] --> BB
    BB -->|"packet serial<br/>460800 baud"| RC["RoboClaw"]
    RC --> M["2 × RS-555 motors<br/>+ encoders"]
    M -->|"encoder counts"| RC
    HT -->|"robot-link over USB<br/>drive x/y, 10 Hz"| RLB
    BROWSER["Phone / laptop browser"] -.->|"LAN or Tailscale"| WEB
    BROWSER -.-> THUD
```

| Device | Address (home) | Tailscale | Ports |
| --- | --- | --- | --- |
| BeagleBone Blue `boneblue-0` | `192.168.1.142` / `boneblue-0.local` | `boneblue-0` | 8888 dashboard · 8675 WebSocket · 3141 bridge status |
| Raspberry Pi 5 `rp5-ubuntu` | `192.168.1.126` / `rp5-ubuntu.local` | the Pi's 100.x IP | 8080 tracker HUD + video · 8081 lidar · 8082 SLAM map |

The Pi and Bone are also linked over USB (`192.168.7.1` ↔ `192.168.7.2`) for robot-link.
The Pi side is documented in the [hailo-tracker](https://github.com/lusher00/hailo-tracker) repo.

---

## How it balances

Every 100 Hz tick the IMU interrupt runs a cascade. The outer position loop turns
"how far am I from where I should be, and how fast am I going" into a lean angle; the
inner pitch PID turns lean error into motor duty; the yaw PID adds a left/right
difference to hold heading. Everything then passes one choke point, the **motion
gate**, which coasts the motors unless the bot is armed, upright and the IMU is live.

```mermaid
flowchart LR
    STICK["Drive / turn command<br/>(stick or Pi)"] --> TGT["Position target<br/>and heading setpoint"]

    subgraph outer["Position hold (encoder based, zone scheduled)"]
        ENC["Wheel encoders"] --> POS["posCorr (distance)<br/>velDamp (speed)<br/>posIterm (slow trim)"]
        TGT --> POS
    end

    POS --> SP["Pitch setpoint<br/>= theta_trim + posIterm<br/>− posCorr − velDamp"]
    SP --> PPID["Pitch PID"]
    IMU["IMU pitch"] --> PPID

    TGT --> YPID["Yaw PID"]
    GYRO["Yaw gyro + encoders"] --> YPID

    PPID -->|"common duty"| MIX["Mixer<br/>duty ± yaw per wheel"]
    YPID -->|"differential"| MIX
    MIX --> GATE{"Motion gate<br/>armed · in bounds · IMU live"}
    GATE -->|"yes"| RC["RoboClaw<br/>duty / velocity / vel+acc"]
    GATE -->|"no"| COAST["coast"]
```

Safety layers around it: the RoboClaw's own current limit, a hardware e-stop on
GPIO1_25, an out-of-bounds tilt cutoff, runaway and stall cutoffs, and bumpers that
physically stop the tilt at about +8° / −12°. See
[Control features and tuning aids](docs/control.md) and
[Configuration](docs/configuration.md).

### Who gets to drive

```mermaid
flowchart TD
    A{"Armed?"} -->|"no"| N1["Nobody drives"]
    A -->|"yes"| B{"Stick off centre?"}
    B -->|"yes"| S["Stick drives (always wins)"]
    B -->|"no"| C{"Pi Drive gate open?"}
    C -->|"no"| S2["Stick (centred) / nobody"]
    C -->|"yes"| D{"Pi command fresh?<br/>(within ttl_ms)"}
    D -->|"yes"| P["Pi drives"]
    D -->|"no"| N2["Nobody: treated as centred stick"]
```

The robot balances in every case; these only choose what it balances *around*.
Details in [Pi drive](docs/pi-drive.md).

---

## The dashboards

Both HUDs work from a phone or laptop on the home network or over Tailscale
([remote access](docs/remote-access.md)).

| Bot HUD, Tuning tab | Bot HUD, Graph tab |
| --- | --- |
| ![Tuning tab: pitch, position and yaw gains edited live](docs/images/hud-tuning.jpg) | ![Graph tab: pitch, position, yaw and motor duty plotted live](docs/images/hud-graph.jpg) |
| Gains for every loop, edited live and saved to `robot.conf`. | Any telemetry series, plotted live at 100 Hz. Every tick is also kept in a RAM ring you can download after a fall. |

| Tracker HUD (Pi), Overview | Bot HUD, Lidar tab |
| --- | --- |
| ![Hailo tracker overview: two camera feeds with detections and the lidar scan](docs/images/tracker-overview.jpg) | ![Lidar tab on the bot HUD](docs/images/hud-lidar.jpg) |
| hailo-tracker on the Pi: YOLOv8 detections on both cameras, the lidar scan with camera fields of view, and the follow target. | The Pi's LDS-006 lidar (polled from its daemon on port 8081) on the bot's own dashboard, with nearest return per sector. It is display only; nothing here feeds the balance loop. |

A full set of captures of every tab lives in [`screenshots/`](screenshots/), made with
[`tools/dashshots.py`](tools/dashshots.py) (headless capture of every tab to PNG + PDF).

---

## Quick start

On the Bone:

```bash
make                    # build
./start.sh -i sbus      # bench run with the RC transmitter
./start.sh -i xbox      # or with the Xbox controller
make install-units      # install the systemd services to start on boot
```

Then open `http://boneblue-0.local:8888/`. Full steps in
[Building and running](docs/build-and-run.md) and, for a new board,
the [Setup guide](docs/setup-guide.md).

---

## Hardware

| Component | Part |
| --- | --- |
| Controller | BeagleBone Blue |
| IMU | Onboard MPU-9250 via custom DMP driver |
| Motor driver | RoboClaw (packet serial, `/dev/ttyO1` at 460800 baud) |
| Motors | RS-555 with 5.2:1 planetary gearbox, quadrature encoders |
| Wheels | BaneBots 4-5/8" (117.475 mm) |
| RC | Jumper T16 (OpenTX) → FrSky R-XSR (SBUS) |
| Vision coprocessor | Raspberry Pi 5 + Hailo-8L NPU, two cameras, LDS-006 360° lidar |

Wiring, the SBUS inverter and channel map are in [Hardware](docs/hardware.md).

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
