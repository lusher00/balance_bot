# Findings and gotchas

[← back to README](../README.md)

- **The operator was choosing the kick direction, and half the choices were
  wrong.** Two buttons, forwards and backwards, each a 50/50 guess — and the
  wrong guess drives the contact patch out from under the robot and lays it
  down harder than it fell. The direction is not a preference: to stand up,
  the wheels must travel *under* the centre of mass, which is the direction
  the balance loop would drive for that lean. The firmware now derives it from
  `theta - theta_offset` and the buttons (and the transmitter's stick) mean
  only "go". The sign needs no calibration of its own: the pitch PID sees
  `error = setpoint - theta`, so a positive lean already produces the duty
  that catches it, with motor polarity baked into `pol_l`/`pol_r` — if the
  robot balances, the kick sign is right. One KICK UP button now.

- **A kick in velocity mode is a crawl, not a shove.** `motor_hal_set_both()`
  turns its argument into a SPEED target when the claw is in velocity mode, so
  `kick_duty 0.35` with `qpps_max 500` asked for 175 QPPS and left the torque
  to a velocity PID tuned for balancing an upright robot. The kick now goes
  through `motor_hal_kick()`, which sends raw PWM (MIXEDDUTY) whatever the
  drive mode is — through the same motion gate — and the default duty is 0.80,
  since it finally means what it says. The claw's current limit is then the
  real ceiling on torque; `kick_amps` raises it for the duration of a press and
  restores it on release, or 0 to leave it alone.

- **The kick was cancelled by the rule it exists to override.** The motion
  gate — the single choke point every drive command passes through — refuses
  motion whenever the effective angle is outside `oob_angle_deg`. A stand-up
  kick only happens *outside* that angle, so every kick was commanded at full
  duty and turned into a coast at the last moment: a twitch of the motors, a
  clean `0.350` in the ring log, and a robot still on its kickstand. The log
  read that way because `robot.c` recorded the commanded duty without checking
  whether the write was accepted. Both fixed: the gate now takes `kick_max_deg`
  as its ceiling while a kick is being written (everything else it checks —
  armed, trying, e-stop, IMU health — still applies), and a refused write is
  reported as zero rather than as the duty that was asked for.

- **A refused kick was indistinguishable from a dead button.** `kick_direction()`
  logged only the kicks that *worked*; the six gates that can turn one down —
  `kick_assist` off, not armed, IMU stale, inside `oob_angle_deg`, past
  `kick_max_deg`, or awaiting a recentre after a timeout — all returned 0 in
  silence. A 63 s ring capture of a press at a perfectly kickable 17.9° showed
  no motor write at all and nothing anywhere to say which gate had said no.
  The reason is now logged once per press, published as `kick_block` in
  telemetry, and shown beside the KICK buttons. The kick's own settings and
  `theta_offset` are in the ring log's config block too — without them a
  recording cannot say whether the effective angle was even in the window.
 (Pi drive, 2026-09-21)

- **The old EXT_INPUT path could never have worked.** It wrote up to a 17° lean
  straight into `theta_ref`, bypassing drive mode and `drive_scale`, and assigned
  the heading target instead of integrating a turn rate -- the same bug the SBUS
  path had fixed, where at most 1° of wheel differential is invisible. It was
  removed rather than repaired; the Pi uses the stick's path.
- **Mode was vestigial.** Nothing implemented IDLE or MANUAL; the dashboard's
  Balance / Ext Ctrl picker only switched that broken UART branch on or off. It
  is now the Pi Drive gate.
- **One `read()` was treated as one command.** With a second client sending at
  10 Hz, two commands in one read would have been parsed as one. The socket now
  frames by JSON object (tested: split, coalesced, bare, braces in strings).
- **Gating the Pi on the RC kill switch blocked it almost always** -- the
  transmitter is usually off and a failsafed receiver reports kill. Removed.
- **"obeying Pi" with zero motion means no target**, not a Bone fault: the
  tracker's Follow card says why it is searching.
- **CLR ESTOP silently undid the claw's configuration.** `motor_hal_roboclaw_reset()`
  sends WriteNVM, which on v4.2.8 resets the controller, then reconnected
  without pushing anything back: after every e-stop clear the claw ran on its
  default current limit and a wiped velocity PID. It now re-applies current
  limit, velocity PID and battery limits (`motor_hal_apply_claw_settings()`).
- **The Claw tab's baud buttons changed only the Bone's side.** Picking anything
  but the claw's actual baud lost the link. Baud is now a single field that asks
  for confirmation first and says outright that the claw's NVM has to match; the
  claw's own rate is in the READ tile's decoded config register.
- **The Claw tab's config readback could claim "differs" right after loading**:
  the in-sync check ran before the controls were seeded from the bot. Fixed,
  and the claw read is now compared against what the bot pushes.
- **The vendored OLED copy had drifted** from oled-utils (no Robot Link support).
  Copy from `~/oled-utils` after every change there; `make install-oled` picks
  it up on the next deploy.

- **No braking: the RoboClaw's minimum current was 0.** `encode_set_max_current`
  (cmd 133/134) sends max and min current; min is the braking limit and was
  sent as 0 on every start. Now min = -max. Verified 2.2-2.95 A braking,
  1208 -> 252 qpps in 0.13 s. The power path was never the problem.

- **The DMP reads acceleration as tilt**, so a bot speeding up reads as leaning
  back and the loop asks for more speed. This caused the "takes off for no
  reason" runs. See Configuration -> Pitch estimate.

- **Jitter was the friction feed-forward stepping.** `friction_ff` was added in
  full once `|cmd| > 0.002`, turning gyro-noise dither into ±0.05-0.09
  bang-bang. It now ramps in over `|cmd|` 0..0.03 (`motor_hal_roboclaw.c`).

- **Yaw rate came from the roll axis.** With `pitch_axis = 1` yaw is `gyro[1]`.

- **Push-yield gives away the spot** whenever velDamp saturates, including a
  Follow turn. Off (`yield_ms = 0`).

- **Too little position authority looks like a take-off.** See Configuration ->
  Position-loop authority.

- **A pose released into a stale hold snaps back.** See Control -> Lean pose.

- **Raising `max_amps` doesn't fix take-offs.** In every take-off log the loop
  asked for < 0.3 duty and < 1.2 A; it never tried to brake.
