# Building and running

[← back to README](../README.md)

For a from-scratch board setup see the [setup guide](setup-guide.md).

## Building

### Dependencies

```bash
# librobotcontrol (BeagleBone Blue)
sudo apt install librobotcontrol librobotcontrol-dev

# ncurses
sudo apt install libncurses5-dev
```

### Build and install

```bash
git clone https://github.com/lusher00/balance_bot
cd balance_bot
make
sudo make install
```

`make install` stops the running service, copies the binary to `/usr/local/bin/`, and restarts.

## Running

### Quick start (bench session)

```bash
./start.sh                    # balance only, all display blocks
./start.sh -i sbus            # SBUS input via R-XSR on /dev/ttyO5
./start.sh -i sbus -d pid     # SBUS + PID display panel
./start.sh -i xbox            # Xbox controller
```

**`start.sh` is a bench tool that replaces the systemd stack, not an addition
to it.** It stops the services, stands up its own copy of everything, and runs
the binary in the foreground so you can watch it and Ctrl-C it. Sequence:

1. Stamps `bbot_run START` into the kernel ring buffer (survives a filesystem death — read it with `dmesg`)
2. Stops `balance_bot_server` and `balance_bot`, and stops `balance_bot_web` if it was running
3. Resets the RoboClaw via WriteNVM (`roboclaw_reset.py`)
4. **Then** clears the latched e-stop (`estop_clear.sh`) — this order matters; clearing before the reset does not take
5. Starts its own `server.js` (WebSocket bridge) in background
6. Starts its own `serve_web.py` (web dashboard) in background on port 8888
7. Runs `balance_bot` in the foreground (ncurses takes over the terminal)

On exit it stamps `bbot_run END`, kills its own children, and restarts
`balance_bot_web` if it stopped it. It deliberately does **not** restart
`balance_bot` or `balance_bot_server` — Ctrl-C is how you make the bot stop,
and bringing it back under systemd would defeat that. Use `rbots` to restore
everything afterwards.

### Systemd service (auto-start on boot)

```bash
make install-units          # copies only the units that changed, reloads if any did
sudo systemctl enable balance_bot balance_bot_server
```

Six services make up a running bot. `botss` shows all of them at once; `rbots`
restarts all of them. Note that `botss` is *status*, not restart.

| Unit | What it is |
|------|------------|
| `balance_bot` | The control binary. Args come from `/etc/default/balance_bot`, not from the unit |
| `balance_bot_server` | Node WebSocket bridge. `Requires=balance_bot` |
| `balance_bot_web` | `serve_web.py` on port 8888 — the dashboard |
| `batt_monitor` | Battery supervision |
| `bbb_oled` | OLED status display (the vendored `oled-utils/oled_status.py`) |
| `robot-link-boned` | The Pi link, from the separate robot-link repo (`~/robot-link`, rsynced from the Mac). Its aliases (`links`, `lstat`, `lsay`, `pioff`, `linkfg`, ...) are in `config/bot_aliases.sh` |

Only `balance_bot.service` and `balance_bot_server.service` are versioned in
`systemd/` today. `batt_monitor` is installed by its own repo's `setup-bone.sh`, robot-link-boned
by robot-link's deploy, and `bbb_oled` by `make install-oled`.

`systemd/wifi-prefer.{service,timer}` is separate and optional — a one-shot
network chooser that runs 45 s after boot.

### Manual

```bash
sudo balance_bot [options]

Options:
  -i <mode>     Input mode: sbus | xbox | ext | none  (default: none)
                ext opens the legacy UART reader, which no longer drives
                anything -- external drive comes from the Pi (see Pi drive)
  -p <file>     Config file                            (default: robot.conf)
  -u <device>   UART device for SBUS or EXT input
  -m <device>   RoboClaw UART device                  (default: /dev/ttyO1)
  -B <baud>     RoboClaw baud rate                    (default: 460800)
  -d <block>    Enable display block (repeatable):
                  sbus | pid | enc | imu | mot | sys | all | none
  -h            Help
```
