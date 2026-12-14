# Web dashboard

[← back to README](../README.md)

To open it away from home, see [Remote access](remote-access.md).

A single-file HTML dashboard (`web/bbot_dashboard_v6.html`) provides full control and telemetry from any browser on the network.

```
web/
  bbot_dashboard_v6.html   # dashboard UI (current)
  serve_web.py             # stdlib HTTP server, no dependencies
```

`start.sh` launches `serve_web.py` automatically. Navigate to:

```
http://boneblue-0:8888/bbot_dashboard_v6.html
```

To run standalone without `start.sh`:

```bash
ssh debian@boneblue-0 "cd ~/balance_bot && python3 web/serve_web.py &"
```

### 100 Hz history ring

The control loop appends every tick to `/dev/shm/bbot_ring_0.csv` /
`bbot_ring_1.csv` — RAM, never the SD card or eMMC. Each segment is 5 MB and
they alternate, so the last ~4–7 minutes at 100 Hz are always on the bot. `t`
is seconds since boot (same clock as telemetry). Each segment starts with the
full config; any config change mid-run writes `# CHANGE t=...` and the new
config block in place.

- Dashboard: **⤓ RING** with a seconds box (0 = everything)
- Direct: `http://boneblue-0:8888/bbot_ring.csv?sec=60`

Nothing to start or stop — when something happens, download it. The 20 Hz
REC CSV likewise marks mid-recording changes with `# CHANGE` lines. Position
fields on the dashboard always show the bot's values (red only while a typed
value has not reached the bot).

### Drive pad (Control tab)

A touch pad for driving from a phone. It sends `{"type":"drive","src":"hud",...}`
through the Pi-drive path with a short TTL, re-sent while held; release,
socket close or disarm sends a zero. `src:"hud"` gives the pad its own slot in
`pi_drive.c` that outranks the Pi while fresh, because robot-link relays the
follower's commands (often zeros) at ~10 Hz and with one shared slot the two
interleaved. When the pad expires the Pi applies again (`tests/test_pi_drive.c`).

- **Lean / Target** picks the bot's `drive_mode`. Lean mode is sign-inverted on
  the bot relative to Target mode, so the pad flips Lean so FWD is +enc in both.
- **Forward: cam0 / cam1** picks the front. cam1 reverses drive only, not
  steering. The video tags show `· FRONT` on the chosen camera.
- Full pad equals full stick: it applies the bot's drive/turn scales.

### Balance-bias box

Reads `lean = measured - (setpoint - posIterm + posCorr + velDamp)`, i.e.
pitch minus trim, and no longer requires the bot to be parked at its target.
**⤓ RING** tries the Settings IP, then the page's host, then `boneblue-0.local`.

### Dashboard tabs

Bottom-left there are two floating boxes, one per board, in the same shape.

The **Bone's** shows the transmitter (on/off from the receiver flags, RC rate,
switch positions, stick values), board health (loop, cpu, load, context
switches, memory, temp — SoC, or the claw's labelled `claw` when the SoC
exposes none), wifi, the dashboard feed, and its services with
start/stop/restart.

The **Pi's** shows its own board — cpu, load against **four** cores, memory,
temp, and the Pi's under-voltage flags including *since boot*, which is the
only record this robot keeps of a brown-out that has already happened — then
its links (wifi address and signal, the RNDIS address with whatever the kernel
named that interface this boot, and whether robot-link is up to the Bone), then
its services. Read straight from the Pi's own `/api/services` rather than
through robot-link, so it still answers when the link is exactly what is
broken; the host follows the Lidar tab's field.

sshd appears on both and is controllable from neither: stopping it from a web
page is how a debuggable board becomes one you have to walk over to. A service
percentage is of one core, so the Pi's are judged against its core count — 241%
of four cores is a busy tracker, not a board in trouble, while 94% on the
Bone's single core is. Either box collapses to a one-line summary when
clicked.

| Tab | Contents |
|-----|----------|
| Control | ARM/DISARM, E-STOP, CLR ESTOP, **KICK** (one press stands it up; the bot picks the direction from the lean, and says beside the button when it refuses), **PARK** (lowers it gently onto the stand and stays armed; yellow marks whichever of KICK or PARK applies), Zero IMU, Zero Encoders, **Pi Drive** gate (with who-is-driving), motor mode picker, encoder readout, MJPEG video with cat overlay |
| PID | Pitch / Position / Yaw picker. Kp/Ki/Kd for pitch and yaw; position shows its zone config instead, since it has no gains. Balance trim lives on the pitch card |
| Graph | Live scrolling plots, dual-axis combined view, series toggle, CSV record/download |
| Claw | **RoboClaw** card: one READ pulls main/logic volts, temp, decoded error and warning flags, battery and current limits (orange where the claw disagrees with what the bot pushes), M1/M2 PID and QPPS, encoder modes, config register (decoded), S3–S5 pin functions. Motor current is two bars, full scale = the claw's own current limit, with a peak tick; click to clear the peaks. **Settings**: drive mode, QPPS, accel, current limit, battery min/max, serial baud, motor and encoder reverse (stacked per side), velocity PID, a one-line "bot in sync / differs", and the card's actions — pull bot values, save robot.conf, download robot.conf to the browser's machine. Restarting services is on the perf HUD, not here |
| RC | Live SBUS channels and switches, channel mapping / scale / invert / deadband, pose (pitch, yaw) and position controls |
| Tune | Tune-quality report for the last recording, saved run history, and A/B comparison including a config diff |
| Lidar | Polar plot of the LDS-006 scan — rings every metre, 0° up, forward 30° in amber, no-return samples not drawn — plus nearest return per 45° sector, RPM counted from the scan, a one-line health summary, typed range, min-signal and Pi host:port, smooth / despeckle toggles, and motor start/stop. Polled straight from the lidar daemon on the Pi (`lds006-lidar-utils`); no lidar data crosses robot-link and none of it reaches the balance loop |
| System | Robot Link / Pi 5 status |
| Debug | Syntax-highlighted raw telemetry JSON |
| Settings | BBB IP/port, Pi 5 IP, video URL, telemetry option toggles |

### Status ribbon

The header ribbon is visible on every tab and carries the things you should
never have to change tabs to see:

```
Batt 12.3V   Claw V 12.1V   Amps 0.31/0.28  pk 1.85   Angle 0.4°   Loop 100
```

`Amps` is live M1/M2 current with a running peak beside it. It is coloured
against the configured current limit, not an absolute number — amber past 75%
of the limit, red at it, where the controller is clamping and the bot is no
longer getting the torque the controller asked for. Click the segment to clear
the peaks.

Below it, the action bar (ARM, ZERO IMU, ENC 0, E-STOP, CLR ESTOP, and the two
recorders) is also always visible.

### ARM button states

**Press to arm, press again to disarm.** Arming fires on the click, which
the browser drops if your finger turns the touch into a scroll of the action
bar, so swiping the bar on a phone won't arm the bot. Disarm fires on the
press itself.

| Look | Label | Meaning |
|------|-------|---------|
| 🟢 Green outline | ▶ ARM | Disarmed |
| 🔴 Red | ■ DISARM | Armed and balancing |
| 🟡 Yellow | ■ DISARM `OOB` | Armed but out of bounds (>oob_angle_deg) — motors held at zero, still armed |

### E-stop recovery

After a fall the RoboClaw latches its e-stop internally. To recover without restarting:

1. Press **CLR ESTOP** in the dashboard (sends `reset_estop` command)
2. Wait ~2 seconds while the BBB runs the WriteNVM reset sequence
3. Press **ARM**
