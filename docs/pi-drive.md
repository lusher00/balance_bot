# Pi drive

[← back to README](../README.md)

The Raspberry Pi 5 runs hailo-tracker, whose follower turns a tracked target
into a drive command (`x` turn, `y` drive, -1..1, the same units as the stick).
robot-link carries it here and robot-link-boned relays it as `{"type":"drive"}`.
The robot always balances; these commands, like the stick, only move what it
balances around. Every control tick, `pi_drive_decide()` picks one source:

| State | Who drives |
| --- | --- |
| `disarmed` | nobody; the gate is shut |
| `gate closed` | the stick, if a transmitter is on; the Pi is ignored |
| `stick` | the stick, whenever it is off centre (it always wins) |
| `no command` | nobody: the gate is open but the Pi's last command expired |
| `applying` | the Pi |

- The **Pi Drive** gate on the dashboard's Control tab starts off at boot, can
  only be opened while armed, and closes on every disarm and e-stop.
- The transmitter is not needed, and its kill switch is deliberately not part
  of the decision: the robot normally runs with the transmitter off, and a
  receiver in failsafe reports "kill".
- The Pi's input goes through exactly the code the stick does -- `drive_mode`,
  `drive_rate`/`drive_scale`, `turn_rate` integration, position-hold behaviour.
  The stand-up kick still reads the stick only; the Pi can never kick.
- A command older than its `ttl_ms` is treated as a centred stick, so a crashed
  tracker, Pi or link stops the robot within ~300 ms.

`make test-pi-drive` runs the arbitration and expiry tests on any machine.
The first real run: robot on its stand, the tracker's max drive and steer low
(0.1 / 0.2), a hand on disarm, and step through the Follow card's "Bone control"
line on the Pi -- `disarmed`, `gate closed`, `gate open, waiting`, `obeying Pi`,
`stick has control` -- as described in robot-link's `docs/DEPLOYMENT.md`.
