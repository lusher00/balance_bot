# Configuration

[← back to README](../README.md)

Per-board calibration lives in [`config/machine/`](../config/machine/README.md).

Everything tunable lives in one sectioned file, `robot.conf`, written atomically
and loaded at startup. It replaces `pidconfig.txt` and
`/etc/balance_bot_imu.conf`; if those are present and `robot.conf` is not, they
are migrated once and then unused.

**Only pitch and yaw have gains.** Position hold is not a PID — it is a
zone-scheduled controller configured entirely by its zones and scales.

```ini
[pitch]
kp = 0.070
ki = 0.020
kd = 0.005
cf_tau = 2.0           # pitch estimate: gyro/DMP complementary filter time
                       # constant, s. 0 = raw DMP pitch. See Pitch estimate.

[yaw]
kp = 0.010
ki = 0.005
kd = 0.000
gyro_scale = 0.000     # 0 = D from the encoder staircase; else gyro Z, scaled
                       # into phi_diff deg/s, sign included. See Yaw Derivative
                       # Source — it is measured from a log, not guessed.

[position]
zone_a = 8000          # outer threshold, ticks. Contract is A > B > C
zone_b = 4000
zone_c = 500
scale_a = 60.000       # tick error / scale = lean bias, deg. Larger = weaker
scale_b = 80.000
scale_c = 200.000
scale_d = 50.000       # inside zone_c, the tightest hold
vel_scale_stop = 5.000
max_correction = 5.000
max_angle_rate = 0.100 # deg per tick, rate-limits the correction
back_to_spot = 0       # 1 = chase the target, 0 = loose hold
drive_mode = 0         # 0 = stick commands lean, 1 = stick moves the target
drive_rate = 300.0     # ticks/s at full stick in target mode
runaway_limit = 300    # max |target - pos|, anti-windup
lead_max = 0           # return-home carrot: max lead over the wheels, ticks. 0 = off
return_rate = 100.0    # ticks/s the carrot walks home (1 tick = 1.27 mm)

[imu]
pitch_offset = 98.5500 # where upright is, from calibration
pitch_axis = 1

[sbus]
drive_channel = 3
turn_channel = 1
drive_scale = 0.250
turn_rate = 60.0       # deg/s of heading at full stick
require_center = 1

[motor]
mode = 0               # 0 = duty, 1 = velocity, 2 = velocity + accel
accel_qpps = 5000      # MODE 2 ONLY — ignored in modes 0 and 1
max_amps = 2.5         # per-motor hardware current limit, 0 = leave controller alone
min_batt_v = 0.0       # RoboClaw main-battery minimum, volts; 0 = leave the claw's own
max_batt_v = 0.0       # RoboClaw main-battery maximum (regen), volts; 0 = keep the claw's
pol_l = -1.0
enc_pol_l = -1.0

[system]
arm_at_boot = 0         # 1 = arm by itself when stood up (see Arm at boot)
oob_angle_deg = 15.0    # |theta - trim| beyond this = out of bounds, motors coast
kick_assist = 1         # 1 = allow the stand-up kick (see Stand-Up Kick)
kick_max_deg = 25.0     # the kick refuses above this |theta - trim|
kick_duty = 0.35        # duty it drives both wheels at
kick_timeout_ms = 1200  # longest single kick before it demands a re-centre
```

Section names changed with the controller rename; `[balance]` and `[steering]`
are still accepted so an older file keeps loading.

### Current limiting

`max_amps` is pushed to the RoboClaw at init, before anything can command
motion, and again whenever it changes from the dashboard. The controller
enforces it in hardware.

**This is the real overcurrent protection.** A fuse opens on I²t over seconds;
a capacitor covers microseconds; the failure mode in between is a stalled motor
holding V/R_winding for as long as the fault lasts. With no back-EMF opposing
it, a small brushed motor at 12 V and ~1 Ω pulls well into double digits, and a
balancing bot reverses constantly — on a reversal the back-EMF *adds* to the
supply across the winding. A bot driving into the floor holds that continuously.

The default of 2.5 A per motor is 5 A total, which sits under a 6 A fuse with
margin. Raise it only after watching real numbers on the ribbon.

Two things worth knowing:

- **Older RoboClaw firmware does not implement the current-limit commands
  (133/134).** `motor_hal_read_current_limit()` exists so you can confirm the
  limit actually took. If it does not read back what you set, the limit is a
  no-op.
- **`accel_qpps` only applies in mode 2.** In mode 1 every setpoint change is a
  step and the controller's velocity PID does whatever duty it takes to hit it
  immediately, so di/dt is unbounded. If current peaks look violent, mode 2
  with a sane ramp is the first lever.

### Battery cutoff on the RoboClaw

`min_batt_v` / `max_batt_v` set the RoboClaw's own main-battery limits (packet
command 57). Below the minimum the claw flags *Main Batt Low*; the maximum is
its over-voltage limit, which matters under regenerative braking. Set them on
the Claw tab (Drive Stage) or in `robot.conf`; 0 leaves the claw's own value.

They are pushed at init, on every change, and after every CLR ESTOP -- because
on firmware v4.2.8 WriteNVM resets the claw's configuration, so nothing can be
"saved into" the RoboClaw once and trusted. The journal shows each push:
`RoboClaw main battery limits: min 9.0 V max 34.0 V (read back ...)`.

Choose the minimum **below** batt_monitor's critical threshold (9.6 V on 3S), so
the orderly shutdown -- Pi first, then the Bone -- happens before the claw stops
the motors; a balancing robot that loses its motors falls over. 9.0 V
(3.0 V/cell) is a reasonable last line. The claw measures at its own terminals,
under load, so compare its main-battery reading with batt_monitor's on the Claw
tab before trusting a number close to the threshold.

**Check what the claw does below the minimum before relying on it**: with the
wheels off the ground, set the minimum just above the pack voltage, drive, and
confirm on a READ that the flag appears and the motors stop -- then set it back.
roboclaw-util's `batt` / `set_batt MIN [MAX]` do the same from a shell with the
service stopped.

A bench supply is a poor instrument here: its meter averages over hundreds of
milliseconds while the events are milliseconds, and a current-limited supply
clips the transient and then shows you the average of what it allowed through.
If the board resets when the motors engage, that reset *is* the measurement.

### Approach profile (the carrot)

How the bot travels to its position target — home after a push, or a new spot
you commanded. Position hold normally chases `enc_pos_target` directly, so the
spring grows with distance: a big error makes it charge, and past ~4 deg of
lean this chassis goes over. With `lead_max > 0` it chases a *carrot* instead:

- the carrot travels toward the target at `return_rate`, speeding up and
  slowing down at `return_accel` so it arrives stopped;
- it is then clamped to within `lead_max` ticks of the wheels, which caps the
  spring at `lead_max / scale_d` degrees of lean however far away the target is.

A push is therefore arrested first (carrot held near the wheels, small spring,
damping does the stopping) and the bot is then walked to the target at a steady
pace. Dashboard move buttons are paced by the same profile. The damping term
subtracts the carrot's achieved speed, so a commanded move is not braked while
it runs, while a push still gets full braking. The carrot restarts at the
wheels whenever the target is re-snapped (arm, disarm, fall, recovery).

Start at `lead_max = 40`, `return_rate = 150`, `return_accel = 100`.
`pos_encError` still shows distance from the target; the correction columns and
the ring's `pos_carrotLead` / `pos_carrotVel` follow the carrot.

### Motion gate

`motor_hal_set_both()` is the only function that sends a non-zero drive command
to the RoboClaw, and it asks a gate registered by `robot.c` immediately before
every send: armed, trying, e-stop not latched, IMU has produced 50 samples, IMU
not stale, `|theta - trim| <= oob_angle_deg`. Any failure sends **coast** (duty
0) instead — not "nothing", which in velocity mode leaves the controller holding
its last speed. Default is deny until the control loop registers the gate. Every
change is logged at WARN: `motion gate: OPEN` / `motion gate: CLOSED -- <reason>`.

### Arm at boot

With `arm_at_boot = 1` the bot sits inert on its kickstand and arms itself when
stood up and held still. The IMU's fused angle starts far off after boot and
slews to the true angle over ~10 s; parked on the side where that slew passes
through 0 it used to arm on the kickstand and drive. So both gates now require
the *estimate* to be still, not just the gyro: "kickstand seen" needs out of
bounds with theta steady within 1 deg for 1 s, and arming needs theta steady
within 1 deg through the 250 ms hold. Rejections log
`arm_at_boot: theta slewing ... NOT arming`.

### Pitch estimate (`[pitch] cf_tau`)

The DMP's pitch is referenced to the accelerometer, so when the wheels
accelerate it reads the acceleration as tilt. In a run-away that misread is
1-2 deg, the whole authority of the position loop, so the bot kept accelerating
while the loop thought it was braking. `robot.c` now blends gyro and DMP:

- gyro bias: mean of the first 2 s, then a 30 s low-pass
- acceleration compensation: wheel acceleration (from `enc_velocity`, 0.2 s
  low-pass) is removed from the DMP pitch as `atan(a/g)` before blending
- `theta = a*(theta + (rate - bias)*dt) + (1-a)*dmp_pitch`, `a = tau/(tau+dt)`;
  resyncs to the DMP when `cf_tau <= 0`, during the first 2 s, or if they
  disagree by more than 15 deg

### Position-loop authority

The hold can only lean the bot as far as `lead_max / scale_d` (the carrot caps
the error the spring sees) plus `pos_i_max`. With `lead_max 120`, `scale_d 180`,
`pos_i_max 0.5` that was about 1.2 deg, less than the trim drift (0.3-1.4) and
IMU misreads (1-2 deg) seen in practice, so the bot crept off at a steady speed.
Current values (`config/overrides.conf`): `lead_max 300`, `pos_i_max 1.5`
(about 3.2 deg), `yield_ms 0` (push-yield off: it re-homed the spot whenever a
Follow turn saturated velDamp), `vel_scale_stop 4.5`, `pos_ki 0.001`. Stiffness
near the spot is unchanged. If slow rocking returns, try `lead_max` ~200.

### Changing values live

`tools/bbset.py` sends config over the WebSocket (`ws://boneblue-0.local:8675`),
no restart:

```bash
python3 tools/bbset.py pos lead_max=300 pos_i_max=1.5 yield_ms=0
python3 tools/bbset.py trim 0.756
python3 tools/bbset.py pid pitch 0.14 0.035 0.01   # kp ki kd, all three required
python3 tools/bbset.py gyro_scale 2.0
python3 tools/bbset.py --dry pos yield_ms=0          # print the JSON only
```

No motion, arm or kick commands. Live values are lost on restart unless they
are also in `config/overrides.conf` (apply with `tools/push_conf.sh`).

### Backing it up

`robot.conf` exists only on the SD card and is excluded from rsync, so a sync
cannot overwrite a live calibration. That also means nothing backs it up:

```bash
make save-config     # on the bot: copies robot.conf into config/machine/
                     # then commit config/machine/
make install-config  # on a fresh board: restores it, never overwrites
```
