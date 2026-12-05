# Control features and tuning aids

[← back to README](../README.md)

Running notes from tuning sessions are in the [tuning log](tuning-log.md).

## Stand-Up Kick

Parked on its kickstand the robot rests at 17–20°, well outside
`oob_angle_deg`, so every actuation path is dead and it cannot be stood up
without picking it up. The kick drives both wheels briefly, in one direction,
to pop it upright — once it crosses back inside `oob_angle_deg` the balance
loop catches it and the kick ends.

Two ways to ask for it, both landing in the same firmware path:

- **Transmitter:** push the drive stick past 25% while it is out of bounds.
  Stick direction sets the kick direction.
- **Dashboard:** hold ⇤ KICK or KICK ⇥ in the action bar.

### This is the only thing allowed to turn the wheels outside the cutoff

So it is fenced in, in `kick_direction()` (`robot.c`) — not in the callers, so
both paths get identical treatment and neither can bypass any of it:

| Guard | Why |
|---|---|
| `armed`, IMU fresh | same preconditions as any other motion |
| `oob_angle_deg < angle ≤ kick_max_deg` | inside, the balance loop owns the wheels; above, it is lying down and a kick only throws it |
| stick/button seen released before each kick | a failsafe frame, a stale packet or a ratcheted throttle resting at its stop cannot hold the wheels on |
| `kick_timeout_ms` per kick | then it refuses until released — a stuck stick cannot spin the wheels indefinitely |
| dashboard request expires after 300 ms | the page repeats the level while held, so a dropped socket or a closed lid stops the wheels rather than latching them |
| goes through `motor_hal_set_both()` | the motion gate still gets its say |

`kick_assist = 0` disables the whole path.

Start with `kick_duty` low and raise it — too little and it rocks without
coming up, too much and it overshoots through vertical and goes over the other
way. The angle it rests at on the kickstand should sit comfortably inside
`kick_max_deg`; if it rests steeper than that, the kick will refuse rather than
attempt a throw from a bad angle.

## Yaw Derivative Source

The steering loop closes on `phi_diff = (phi_right - phi_left) / 2`, in degrees
of wheel rotation. That signal has exactly one resolution:

```
360 / ENCODER_TICKS_PER_REV / 2  =  360 / 145.1 / 2  =  1.2405 deg per count
```

Every value it can ever take is a multiple of 1.2405. It is a staircase, and
numerically differentiating a staircase gives an impulse per step, not a rate.
At `yaw kd = 0.0005` and 100 Hz one count produces

```
0.0005 * 1.2405 / 0.01  =  0.060  of duty differential
```

while the proportional response to the same count is `0.005 * 1.2405 = 0.0062`.
The derivative kicks ten times harder than the proportional term, off a signal
that carries no rate information at all.

Measured, 2026-09-20 (`bbot_ring_1789927479098`, 65 s parked and upright,
heading wandering +/-5 counts):

| | |
|---|---|
| yaw `d_term` rms | 0.0338 |
| yaw `p_term` rms | 0.0081 |
| yaw output rms | 0.0363 (i.e. almost entirely D) |
| output sign reversals | 25 / s |
| `mot_dutyDiff` rms | 7% |
| wheel travel | 1786 counts, to net out 5 |

That is a quantisation limit cycle: one count -> D impulse -> duty differential
-> the wheels move -> the next count. It is what the idle yaw jitter has always
been, and it is worse on the kickstand because the wheels are unloaded.

The IMU measures chassis yaw rate directly (gyro Z, `state.psi_dot`), smoothly
and with no staircase. `yaw_gyro_scale` converts it into `phi_diff` units so
`kd` keeps its meaning:

```
phi_diff_rate [deg/s] = psi_dot [deg/s] * yaw_gyro_scale
yaw_gyro_scale        ~ track_width_mm / WHEEL_DIAMETER_MM     (magnitude)
```

**`yaw_gyro_scale = 0` keeps the old encoder derivative**, which is the default
— the sign depends on how the IMU is mounted, so it is measured, not assumed.

### Calibrating it

The ring logs `yaw_psiDot` (raw gyro Z, deg/s) and `yaw_encRate` (the
differenced staircase) every tick, so one ordinary run gives both sign and
magnitude. The scale does **not** have to be set first — `yaw_psiDot` is the
unscaled sensor, so it is populated even while `yaw_gyro_scale` is 0.

1. Kickstand. Turn the bot left and right by hand for ~20 s, at any point
   during a normal capture.
2. Dump the ring and run `python3 tools/yaw_gyro_scale.py <ring.csv>`.
3. It fits `yaw_encRate = k * yaw_psiDot` through the origin over the whole run
   and prints `k`, sign included. A negative `k` means the IMU is mounted so
   +gyro Z is −phi_diff; that is expected, not a mistake. It refuses to give a
   number if the correlation is weak, which would mean gyro Z is not the axis
   the wheels turn about.
4. Enter the value at Tuning → steering → **D src**. The dashboard shows both
   rates live underneath the box; they should now trace the same curve.

Sanity check before trusting it: with the wheels off the ground and the loop
enabled, idle `mot_dutyDiff` should collapse from ~7% rms to near zero, and the
yaw output should stop reversing sign tens of times a second.

Even with this fixed, heading itself is still only known to 1.2405 deg — the
loop cannot hold tighter than about +/-0.6 deg. The gyro fixes the *damping*,
not the *resolution*.

## Balance Trim

The single most misleading fault on this machine. The balance point is where the
centre of mass sits over the tyre contact patch — not something you can see, and
with the battery and controller distributed unevenly it is not the geometric
centreline. Worse, the pitch integrator winds up to compensate, so the robot
balances happily at the wrong angle and never falls. The error shows up only as
a slow creep, which reads as a drive fault.

So do not set it by eye. Measure the drift:

```bash
# record ~30s of balancing from the dashboard, then
python3 tools/trim_from_log.py <log.csv>
```

```
net travel -11 ticks = -0.04 m over 80.9s
TRIMMED. Mean drift +0.03 is inside +/-0.3
```

If it reports creeping, nudge the trim by the suggested amount and record again.
Two or three rounds is normal. The dashboard's Tune tab reports the same thing
without the export.

## Tune Analysis

Every recording is scored, in the browser on the Tune tab and from the CLI:

```bash
python3 tools/analyze_tune.py <log.csv>              # full report
python3 tools/analyze_tune.py before.csv after.csv   # what changed
python3 tools/analyze_tune.py *.csv --brief          # one line each
```

| Section | Question it answers |
|---------|--------------------|
| Trim | Does it hold station, or creep? |
| Balance | How tightly does it track upright, and is it running out of authority? |
| Ringing | Is there one dominant oscillation, and how big? |
| Position | How well does station-keeping hold? |
| Effort | How hard is it working, and is one side working harder? |
| Health | Did the control loop keep up — is this run even trustworthy? |

Each metric prints against a stated threshold, followed by a prioritised list of
what to try next. Comparison mode also diffs the config the two runs were
recorded under, so "did that help?" and "what did I actually change?" are
answered together.

## Safety cutoffs

Both latch `g_oob_cut` (motors coast) until disarm and re-arm, and log a
`WARN`, so the bot cannot re-engage into a second dash.

- **Runaway:** `|enc_velocity| > 50` ticks/tick for 0.2 s (`RUNAWAY:`). Pushes
  peak around 40. Fast driving trips it too.
- **Stall:** `|duty| > 0.8` on either wheel with `|enc_velocity| < 1` for 2 s
  (`STALL:`). Before this, a bot pinned against an obstacle sat at full duty
  and ~5 A for 35 s because its pitch was inside the OOB angle.

Constants are in the cutoff block in `src/robot.c` (`RUNAWAY_VEL`, `RUNAWAY_TICKS`).

## Lean pose and re-homing

The lean/pose control writes `theta_ref` directly, which commands
acceleration. While a pose is active the position hold re-homes its target to
the wheels every tick and clears its integrator and carrot. When the pose
returns to zero the hold ramps back in from zero over `hold_after_oob_ms` and
holds where the bot stopped. Before this it kept the old spot and took over
with its whole stale correction the moment the pose hit zero: a 5 deg setpoint
step that snapped the bot back toward where it started.

## Checking which build is on the bot

Every ring segment's header has a line like

```
# build: Dec  4 2026 17:35:55 accel_comp=1 ff_ramp=1 runaway_vel=50 stall_cut=1 pose_rehome=1
```

No `# build:` line, or missing tags, means the bot runs an older binary: sync
and `make install`.
