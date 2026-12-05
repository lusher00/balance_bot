# Architecture

[← back to README](../README.md)

```
┌─────────────────────────────────────────────────────────┐
│                    balance_bot (C)                       │
│                                                         │
│  IMU interrupt @ 100Hz                                  │
│  └── imu_apply_transform()                              │
│  └── pitch PID  → motor mixing → RoboClaw               │
│  └── yaw PID    ┘                                       │
│                                                         │
│  Main loop @ 100Hz                                      │
│  └── sbus_update() / xbox_update()                      │
│  └── position hold (encoder-based)                      │
│  └── telemetry_update()                                 │
│  └── ipc_broadcast_telemetry()  ──→ Unix socket         │
└────────────────────┬────────────────────────────────────┘
                     │ /tmp/balance_bot.sock
┌────────────────────▼────────────────────────────────────┐
│               server/server.js (Node.js)                 │
│   Unix socket client  ←→  WebSocket server :8675        │
└────────────────────┬────────────────────────────────────┘
                     │ WebSocket ws://boneblue-0:8675
                     ▼
              bbot_dashboard_v6.html
              http://boneblue-0:8888
```

### Source Files

| File | Description |
|------|-------------|
| `src/main.c` | Entry point, argument parsing, subsystem init |
| `src/robot.c` | IMU interrupt, PID loop, motor output, main run loop |
| `src/pid.c` | Generic PID controller with anti-windup |
| `src/robot_config.c` | Single sectioned `robot.conf`: gains, position, IMU, SBUS, motor. Atomic writer, migrates from the old files once |
| `src/imu_config.c` | IMU axis remapping, calibration offsets, `imu_offsets_calibrate()` |
| `src/ipc_server.c` | Unix socket server, JSON telemetry, command parsing |
| `src/telemetry.c` | Telemetry data collection from all subsystems |
| `src/mpu_dmp.c` | Custom MPU-9250 DMP driver (no librobotcontrol dependency) |
| `src/roboclaw.c` | RoboClaw packet-serial driver |
| `src/motor_hal_roboclaw.c` | Motor HAL backend: RoboClaw duty/velocity/velocity+accel |
| `src/roboclaw_estop.c` | Hardware e-stop on GPIO1_25, resolved from the GPIO controller at runtime (sysfs numbering shifts between kernels) |
| `src/input_sbus.c` | SBUS frame parser, custom baud rate, channel decode |
| `src/input_xbox.c` | Xbox controller via Linux joystick API |
| `src/display.c` | ncurses live display, threaded redraw |
| `src/pi_drive.c` | Pi drive commands: store with expiry, the gate, and the per-tick "who drives" decision |
| `src/uart_input.c` | Legacy `PKT,x,y,conf` UART reader. Still built and opened by `-i ext`, but nothing reads it since 2026-09-21 |
| `tests/test_pi_drive.c` | Host test for the Pi drive arbitration: `make test-pi-drive` |

| Tool | Description |
|------|-------------|
| `tools/bbset.py` | Live config over the WebSocket: position keys, trim, pitch/yaw PID, gyro_scale. No motion commands |
| `tools/dashshots.py` | Headless dashboard screenshots (PNG per tab + PDF) |
| `tools/analyze_tune.py` | Tune-quality report from a telemetry CSV; compares runs |
| `tools/trim_from_log.py` | Balance trim from measured drift, not by eye |
| `tools/check_link.sh` | Finds undefined symbols without linking |
| `tools/bbot_watch.py` | 1 Hz system recorder for diagnosing lockups |
| `tools/wifi_prefer.sh` | Picks the best available network once, 45 s after boot. `iwd` has no priority field and does not roam between SSIDs, so the ordering has to live outside it |
| `bashrc.bone` + `config/bot_aliases.sh` | The shell environment (`bashrc.bone`) and this project's service/tool aliases (`bot_aliases.sh`, sourced from the repo); `bhelp` / `ahelp` list both. Install with `./config/install_bashrc.sh --apply`, which refuses if the two files define the same name |

## Node.js Bridge (`server/`)

Bridges WebSocket clients to the C process via Unix domain socket.

```bash
cd server && npm install && node server.js
```

Managed by `balance_bot_server.service`.

## IPC Command Reference

Commands are JSON sent over WebSocket to `server.js`, which forwards them to the Unix socket:

| Command | JSON |
|---------|------|
| Arm / disarm | `{"type":"arm","value":true}` |
| E-stop (assert) | `{"type":"e_stop"}` |
| Clear e-stop (WriteNVM reset) | `{"type":"reset_estop"}` |
| Set mode | `{"type":"set_mode","value":1}` — still accepted and reported, but no longer changes behaviour: the robot always balances and drive input comes from the stick or the Pi |
| Pi drive gate | `{"type":"pi_drive","value":true}` — only stays open while armed; shut again on disarm and e-stop |
| Pi drive command | `{"type":"drive","x":0.2,"y":0.3,"ttl_ms":300}` — sent by robot-link-boned ~10 Hz; x turn (+ right), y drive (+ forward), -1..1; expires after `ttl_ms` (50..1000) |
| Set gains | `{"type":"set_pid","controller":"pitch","kp":40,"ki":0,"kd":5}` |
| Enable controller | `{"type":"set_controller","controller":"yaw","enabled":true}` |
| Save config | `{"type":"save_pid"}` |
| Stand-up kick config | `{"type":"set_kick","assist":1,"duty":0.8,"max_deg":25,"timeout_ms":1200,"amps":6}` — all optional, clamped and saved; `duty` is raw PWM, `amps` 0 keeps the claw's own limit |
| Download robot.conf | `{"type":"get_conf"}` — the bot answers with `{"type":"conf_file","name":...,"text":...,"truncated":false}`, the file verbatim; the dashboard saves it client-side |
| Service control | `{"type":"service","unit":"bbb_oled\|batt_monitor\|robot-link-boned\|balance_bot\|balance_bot_server\|all","action":"start\|stop\|restart"}` — balance_bot and balance_bot_server accept restart only; `all` + start/stop covers the auxiliary units |
| Zero IMU + encoders | `{"type":"zero_imu"}` |
| Zero encoders only | `{"type":"zero_encoders"}` |
| Position hold config | `{"type":"set_pos_config","zone_a":8000,"scale_d":80,...}` |
| Motor config | `{"type":"set_motor_config","mode":0,"max_amps":2.5,"min_batt_v":9.0}` — `max_amps` >30 is rejected, not clamped; battery limits must be 0 or 6–34 V with min below max |
| Read the RoboClaw | `{"type":"read_claw_hw"}` — the result arrives as `claw_hw` in the next config message (PID/QPPS, encoder modes, config, volts, temp, status bits, battery and current limits, pin functions) |
| Clear current peaks | `{"type":"reset_amp_peaks"}` |
| RC mapping | `{"type":"set_sbus_config","drive_channel":3,"drive_scale":0.25}` |
| Nudge pose / position | `{"type":"nudge","axis":"pose","delta":0.1}` — axes: `pitch` (trim), `pose` (lean), `yaw`, `fwd` |
| Telemetry options | `{"type":"set_telemetry","encoders":true,"pid_states":true}` |
| Arm at boot | `{"type":"set_arm_at_boot","value":true}` — persists to `robot.conf` immediately |

Controller names are `pitch`, `position` and `yaw`. The older `balance` and
`steering` are still accepted, so an out-of-date browser tab keeps working.

The socket splits the byte stream into whole JSON objects, so several commands
may arrive in one read (robot-link does this at 10 Hz) and newline-terminated
and bare senders both work. Every command is answered with `{"status":...}`.

Every telemetry packet also carries
`"pi_drive":{"gate":bool,"state":"...","applying":bool}` whatever the telemetry
toggles are; robot-link reads it to tell the Pi whether it is obeyed.

Send one by hand with:

```bash
echo '{"type":"set_pos_config","drive_mode":1}' | socat - UNIX-CONNECT:/tmp/balance_bot.sock
```
