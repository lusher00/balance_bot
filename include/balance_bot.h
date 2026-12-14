// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2025-2026 Ryan Lush <ryan.lush@gmail.com>
//
// This file is part of balance_bot, licensed under the PolyForm
// Noncommercial License 1.0.0. You may use, study, modify, and share
// it for any noncommercial purpose. Commercial use requires a separate
// license from the author -- contact ryan.lush@gmail.com.
// Full license text: see the LICENSE file in the project root, or
// https://polyformproject.org/licenses/noncommercial/1.0.0/

/**
 * @file balance_bot.h
 * @brief Main header for balance_bot
 *
 * Primary header — includes all module interfaces for the
 * balance_bot self-balancing robot with iPhone app integration.
 *
 * Architecture:
 * - balance:  Angle controller — keeps robot upright
 * - position:    Position controller — drives via lean angle (optional)
 * - yaw:      Yaw controller — turns left/right
 * - uart_input:    Generic packet-based UART input (external coprocessor, etc.)
 * - roboclaw:      Packet-serial motor driver over a dedicated UART
 * - ipc_server:    Unix-socket bridge to Node.js / iPhone app
 * - telemetry:     Real-time state broadcast to iPhone
 */

#ifndef BALANCE_BOT_H
#define BALANCE_BOT_H

#include "rc_compat.h"
#include <stdbool.h>
#include <stdint.h>
#include "debug_config.h"
#include "motor_hal.h"

// ============================================================================
// CONFIGURATION
// ============================================================================

#define SAMPLE_RATE_HZ 100
#define DT 0.01f

// Control limits
#define MAX_THETA_REF 17.0f // Max lean angle command (deg)
#define MAX_YAW_CMD 1.0f   // Legacy: normalised steering, still used by MODE_EXT_INPUT
// How far the steering heading target may lead the actual heading, in degrees
// of phi_diff. Anti-windup: without it, holding the turn stick while the wheels
// are blocked (or the bot is lifted) winds the target up without limit and the
// bot spins hard the instant it regains traction.
#define MAX_YAW_LEAD 90.0f

// PID default gains (tunable via iPhone app)
#define PITCH_KP 0.050f
#define PITCH_KI 0.015f
#define PITCH_KD 0.005f
#define YAW_KP 0.010f
#define YAW_KI 0.000f
#define YAW_KD 0.002f

/* Where the steering loop's DERIVATIVE comes from.
 *
 * The loop closes on phi_diff = (phi_R - phi_L)/2, which moves in steps of
 * 360/ENCODER_TICKS_PER_REV/2 = 1.2405 deg -- one encoder count. That is the
 * whole resolution of the signal. Differentiating it numerically turns each
 * count into a one-tick impulse of kd * 1.2405 / dt: at kd 0.0005 and 100 Hz
 * that is 0.060 of duty differential, while kp * 1.2405 = 0.0062 -- the
 * derivative kicks TEN TIMES harder than the proportional response to the same
 * count. Log 2026-09-20 bbot_ring_1789927479098, 65 s parked and upright with
 * the heading wandering +/-5 counts: yaw d_term rms 0.0338 vs p_term 0.0081,
 * output reversing sign 25x/s, 7% rms duty differential, and 1786 counts of
 * wheel travel to net out 5. A quantisation limit cycle, and it is what the
 * bot's idle yaw jitter has always been.
 *
 * The IMU already measures chassis yaw rate directly (gyro Z, state.psi_dot),
 * continuous and with no staircase. yaw_gyro_scale converts it into the
 * phi_diff units the loop works in, so kd keeps its meaning:
 *
 *     phi_diff_rate [deg/s] = psi_dot [deg/s] * TRACK_WIDTH_MM / WHEEL_DIAMETER_MM
 *
 * The SIGN is part of the scale and depends on how the IMU is mounted, so the
 * default is 0 = use the encoder derivative, exactly as before. Set it nonzero
 * to switch the D term to the gyro. The ring logs yaw_gyroRate and yaw_encRate
 * side by side so one run tells you both sign and magnitude -- see
 * README.md "Yaw derivative source". */
#define YAW_GYRO_SCALE_DEFAULT 0.0f
/* Yaw authority in the mixer. left = balance - yaw, right = balance + yaw,
 * and with no limit the yaw loop had equal say to balance: 2026-10-07
 * bbot_ring_1791397494105 t=2462.0-2462.6, one wheel current-limited, yaw
 * error ran 8 -> 90 deg, yaw_output 0.60, right duty pinned at 1.00 while the
 * left got 0.0-0.28 of a 1.12 balance command. Spun and fell in 0.6 s. The
 * push capture (1791396277660 t=1229.05) shows the same: wheels commanded in
 * OPPOSITE directions mid-fall. Heading is never worth the balance.
 *   yaw_max_authority  hard cap on |yaw_output| (duty)
 *   yaw_taper_start    |balance_output| above which the cap shrinks linearly
 *                      to 0 at |balance_output| = 1.0  */
#define YAW_MAX_AUTHORITY_DEFAULT 0.15f
#define YAW_TAPER_START_DEFAULT 0.5f
/* 2026-10-09: the 0.15 cap killed steering. Yaw kp 0.005 x a 15 deg nudge is
 * 0.075 duty, and with a 45 deg nudge (the IPC limit) 0.225 -- clamped to
 * 0.15, i.e. 150 QPPS of differential at qpps_max 1000, which the RoboClaw's
 * velocity loop does not deliver (measured: commands under ~200 QPPS all
 * produce 10-15). Before the cap a 90 deg lead gave 0.45 and the bot turned.
 * So the cap is split: max_authority while merely holding heading (where the
 * differential is noise and the captures show it steals the balance), and
 * max_authority_turn while a turn is being COMMANDED -- stick off centre, a
 * Pi x command, or a dashboard yaw nudge in the last YAW_TURN_CMD_HOLD_MS.
 * The taper above taper_start applies to both.
 * turn_ff: differential duty added directly from the stick/Pi x while held,
 * so a turn starts without waiting for the heading error to grow past the
 * velocity-mode dead zone. The heading loop then holds where it ends up. */
#define YAW_MAX_AUTHORITY_TURN_DEFAULT 0.40f
#define YAW_TURN_FF_DEFAULT 0.25f
#define YAW_TURN_CMD_HOLD_MS 2000
/* Pitch D source. 0 = difference the DMP angle (old), 1 = gyro rate
 * (state.theta_dot). Measured 2026-10-07 bbot_ring_1791395611843: the
 * differenced angle carries 134 units in the 10-49 Hz band against 28 for the
 * gyro, identical below 10 Hz (r=0.88, same sign). Five times the HF noise
 * into the duty through kd for no damping gained. */
#define PITCH_D_SRC_DEFAULT 1
/* Pitch complementary filter time constant, seconds (0 = use the DMP angle
 * as is). Under hard wheel acceleration the DMP's accelerometer correction
 * reads the push as tilt: ring 1796300366068 t=3742.5-3744.7 measured pitch
 * ROSE 2.2 deg while the gyro said the body was rotating the other way at
 * 4 deg/s -- ~8 deg of error, the loop chased it and the bot ran off. With a
 * filter the gyro owns everything faster than tau and the DMP only corrects
 * the slow drift. */
#define PITCH_CF_TAU_DEFAULT 2.0f

/* ── Stand-up kick ────────────────────────────────────────────────────────
 * Parked on the kickstand the robot rests at 17-20 deg, well outside
 * oob_angle_deg, so every actuation path is dead and it cannot be stood up
 * without picking it up. This lets the drive stick (or the dashboard's
 * hold-to-kick button) drive both wheels briefly to pop it upright, at which
 * point it crosses back inside oob and the balance loop catches it.
 *
 * This is the ONLY thing allowed to turn the wheels outside the out-of-bounds
 * cutoff, so it is fenced in hard:
 *   - armed, IMU fresh, and |theta - trim| inside (oob_angle_deg, kick_max_deg]
 *   - never above kick_max_deg: past that it is lying down, not resting, and a
 *     kick just throws it
 *   - the stick must be seen at centre before each kick, so a failsafe frame,
 *     a stale packet or a ratcheted throttle sitting at its stop cannot hold
 *     the wheels on
 *   - one kick may run for kick_timeout_ms at most, then it refuses until the
 *     stick (or button) returns to centre
 *   - it goes through motor_hal_set_both(), so the motion gate still applies
 *   - the instant the angle comes back inside oob the kick stops and the
 *     balance loop owns the wheels again
 * Set kick_assist = 0 to disable the whole path. */
#define KICK_ASSIST_DEFAULT 0 /* OFF by default since 2026-12-08: a failed duty-1.0 kick wrecked the bot. Re-enable explicitly. */
#define KICK_MAX_DEG_DEFAULT 25.0f
/* Raw PWM, not a velocity-mode number: motor_hal_kick() bypasses the drive
 * mode. 0.35 was inherited from when this went through set_both, where in
 * velocity mode it meant 175 QPPS — a crawl, with the torque left to a PID
 * tuned for balancing. Standing a robot up wants most of the voltage there
 * is. The claw's own current limit is what keeps it honest. */
#define KICK_DUTY_DEFAULT 0.0f /* was 0.80; kick disabled by default 2026-12-08 */

/* Current limit, amps per motor, applied for the duration of a kick and
 * restored on release. 0 = leave the claw's configured limit alone, which is
 * the right default: raising it is a decision about the motors, not about the
 * software. Two serial round trips per press, none per tick. */
#define KICK_AMPS_DEFAULT 0.0f
#define KICK_TIMEOUT_MS_DEFAULT 1200
#define KICK_STICK_DEADBAND 0.25f   /* stick deflection that counts as a request */

#define DRIVE_PHI_DEADZONE 2.0f

// position hold controller — encoder-tick-based hold/drive
// These defaults initialise g_pos_config in robot.c.
// Use set_pos_config IPC command or the iPhone app to tune at runtime.
#define POS_ZONE_A_DEFAULT 8000
#define POS_ZONE_B_DEFAULT 4000
#define POS_ZONE_C_DEFAULT 1000
#define POS_SCALE_A_DEFAULT 600.0f
#define POS_SCALE_B_DEFAULT 800.0f
#define POS_SCALE_C_DEFAULT 1000.0f
#define POS_SCALE_D_DEFAULT 500.0f
#define POS_VEL_SCALE_STOP_DEFAULT 60.0f
#define POS_VEL_SCALE_MOVE_DEFAULT 70.0f
#define POS_VEL_SCALE_TURNING_DEFAULT 70.0f // Turning authority reduction at speed
#define POS_STOPPED_VEL_DEFAULT 40
#define POS_MAX_CORRECTION_DEFAULT 10.0f
#define POS_MAX_ANGLE_RATE_DEFAULT 0.05f // deg/tick — ramps 0.5°/s at 10 Hz vel window
/* Drive stick interpretation. Defaults to the legacy lean mode so behaviour is
 * unchanged until you deliberately switch it. drive_rate 300 ticks/s is about
 * 1.0 m/s at full stick; runaway_limit 300 ticks is about 1.0 m of lead, well
 * inside zone_c so the loose-hold abandon branch never fires because of it. */
#define POS_DRIVE_MODE_DEFAULT 0
#define POS_DRIVE_RATE_DEFAULT 300.0f
#define POS_RUNAWAY_LIMIT_DEFAULT 300
/* Approach profile / carrot (see robot.c). 0 = off, the old behaviour. */
#define POS_LEAD_MAX_DEFAULT 0
#define POS_RETURN_RATE_DEFAULT 100.0f   /* ticks/s ~ 127 mm/s (1 enc_pos tick = 1.27 mm) */
#define POS_RETURN_ACCEL_DEFAULT 200.0f  /* ticks/s^2 ~ 0.25 m/s^2, ~1.5 deg of lean */
#define POS_BACK_TO_SPOT_DEFAULT 1       // Full zone hold by default
/* After an OOB clear the bot is still swinging through upright at 30-76 deg/s
 * (2026-10-07 ring captures, nine clears). The position loop re-armed on the
 * same tick and had velDamp and posCorr saturated within 150 ms, so the pitch
 * setpoint was at +/-3 deg before the body was upright -- it fought the catch.
 * For this long after a clear the position loop contributes nothing: target
 * tracks the wheels, correction and damping are 0, and the pitch loop alone
 * arrests the swing. Then the rate limiter eases the hold back in. */
#define POS_HOLD_AFTER_OOB_MS_DEFAULT 500
/* Push yield. Under a sustained push the hold loop leans into the hand at its
 * full cap (velDamp 2.0 + posCorr 1.0 = 3+ deg) with ~0.1 duty, for as long
 * as the push lasts -- 2026-10-09 bbot_ring_1791436262807 t=929.8-930.6,
 * 2026-10-08 ...540143 t=357.6-358.1. When the hand leaves, that stored lean
 * plus the wheel motion is a 40 deg/s fall before the controller has done
 * anything, and the recovery is what hits the current limit. Clean holds
 * never saturate velDamp at all (671edc06: 0 ticks); pushes hold it there
 * for 60-135 ticks. So: saturated for yield_ms -> give up the spot. Target
 * follows the wheels, spring is 0, damping is scaled by yield_damp_gain.
 * Ends once the wheels have been below stopped_vel for yield_ms, then the
 * hold ramps back in over hold_after_oob_ms. Logged as pos_hold=3. */
#define POS_YIELD_MS_DEFAULT 300
#define POS_YIELD_DAMP_GAIN_DEFAULT 0.25f
/* 2026-10-10: in mode 0 the hold's own swing reaches encVel 8-14, which
 * saturates velDamp at vel_scale_stop 3.7 and tripped the yield 16 times in
 * two sessions with no push (yaw error 1-5 deg) -- each one re-snapped the
 * target 20-60 ticks and the bot walked across the floor. A push drags it
 * 150-300 ticks from the target; the swing stays within +/-40. So the yield
 * also requires |target - position| above this. */
#define POS_YIELD_ERR_TICKS_DEFAULT 120
#define POS_KI_DEFAULT     0.0f          // off — opt in from the dashboard
#define POS_I_MAX_DEFAULT  2.0f          // deg; ~4x the standing lean seen so far
#define POS_VEL_DAMP_MAX_DEFAULT 0.0f    // 0 = unlimited, original behaviour
#define POS_VEL_DAMP_FC_DEFAULT 0.0f     // off — opt in from the dashboard
#define POS_VEL_SRC_DEFAULT 0            // RoboClaw speed registers — known good
#define POS_DEADBAND_DEFAULT 2           // ticks; 2 = 2.6 mm = 0.1 in
// How often the RoboClaw is polled for wheel speed (ms).
//
// This is a POLL RATE, not a measurement window: roboclaw_encoder_speeds()
// returns an instantaneous hardware QPPS reading, and the /10 applied in
// robot.c is a pure unit conversion (pulses/sec -> ticks/100ms). So changing
// this does NOT rescale enc_velocity and does NOT invalidate vel_scale_stop.
//
// Was 100, which held one sample for 10 control ticks. Measured against
// d(enc_pos)/dt, reported velocity lagged true velocity by ~102 ms — 19 deg of
// phase error on the position hold damping term at the observed ~1.9 s position limit
// cycle. Damping that far out of antiphase stops opposing motion and starts
// behaving like a position term, producing a ~100-150 mm rocking oscillation
// that no value of vel_scale_stop or scale_d could remove.
//
// One serial round-trip per poll. If loop_hz drops below ~100, raise this.
#define POS_VEL_PERIOD_MS 40

/* Encoder velocity: least-squares slope of enc_pos over a sliding window,
 * computed every control tick. Three windows are evaluated simultaneously so a
 * single run picks the winner from data instead of from a simulation -- the
 * first attempt at this was chosen by simulation, and the simulation modelled
 * the incumbent as far worse than it is. See the comment in robot.c.
 *
 * Approximate lag is (win-1)/2 control ticks: 25 ms, 55 ms, 95 ms.
 * The RoboClaw incumbent measured 50-100 ms BEHIND the 6-tick estimate. */
#define POS_VEL_WIN_SHORT 6
#define POS_VEL_WIN_MID   12
#define POS_VEL_WIN_LONG  20
#define POS_VEL_WIN_MAX   20    /* must be >= the largest of the three */

/* 0 = RoboClaw speed registers control the loop (known good, default)
 * 1 = short window controls, 2 = mid, 3 = long
 * All candidates are computed and logged regardless.
 *
 * Sep 2 2026 -- set to 2 (mid window).  The RoboClaw's own speed registers are
 * polled every POS_VEL_PERIOD_MS and held, and measured against the true
 * derivative of enc_pos they lead position by only +76.9 deg at the 0.33 Hz
 * wander frequency where +90 is ideal.  The mid window gives +86.0.
 *
 * That 13 deg matters more than it looks, because velocity damping closes an
 * inner loop (velocity -> lean -> acceleration -> velocity) whose stability is
 * set by the phase its velocity signal carries.  With a late signal there is no
 * good gain: vel_scale_stop=7 is underdamped, 5 is the optimum, and 3.5 sends
 * the damping term up 8.7x for a 1.43x gain increase and pins the lean command
 * at its clamp.  Gain cannot fix phase.
 *
 * IMPORTANT -- the two sources are NOT the same scale.  Measured over a 95 s
 * run, enc_vel_mid = 1.255 x vel_claw (r = 0.934).  Since vel_damp is
 * enc_velocity / vel_scale_stop, changing this constant without also scaling
 * vel_scale_stop raises the damping gain by 26% as a side effect -- on a loop
 * where 43% was catastrophic.  vel_scale_stop must go 5.0 -> 6.3 in robot.conf
 * at the same time, which holds the gain constant and leaves phase as the only
 * thing that changed. */
#define POS_VEL_USE_LSQ 0   /* compile-time DEFAULT only; pos_config.vel_src
                             * overrides it at runtime. Left at 0 so a board
                             * with no robot.conf comes up on the known-good
                             * source. */

/**
 * @brief Runtime-tunable parameters for the position hold (hold/drive) controller.
 *
 * All fields are readable and writable at runtime via the IPC set_pos_config
 * command and the iPhone app.  Initialised from the _DEFAULT macros above.
 *
 * Zone thresholds (ticks): A > B > C, with D being the tightest deadband
 * (error inside zone C).  scale_* divides the raw tick error to produce a
 * lean-angle bias in degrees.  vel_scale_* divides the 100 ms tick velocity
 * for damping / back-EMF compensation.
 */
typedef struct
{
    int32_t zone_a; // Outer zone threshold (ticks)
    int32_t zone_b;
    int32_t zone_c;
    float scale_a; // Tick-error → lean-angle divisor, zone A
    float scale_b;
    float scale_c;
    float scale_d;           // Inside zone C (tightest hold)
    float vel_scale_stop;    // Velocity damp divisor when holding
    float vel_scale_move;    // Back-EMF comp divisor when driving
    float vel_scale_turning; // Reduces turning authority at speed (position-hold-style)
    int32_t stopped_vel;     // Ticks/100ms threshold for "stopped" detection
    float max_correction;    // Maximum lean-angle correction position hold may inject (deg)
    float max_angle_rate;    // Max correction change per main loop tick (deg/tick)
                             // Rate-limits position hold output to prevent slamming theta_ref.
                             // reference implementation uses 1°/loop at 500Hz ≈ 5°/loop at 100Hz.
    /* Which velocity estimate drives the damping term:
     *   0 = RoboClaw speed registers (polled every POS_VEL_PERIOD_MS and held)
     *   1 = least-squares over POS_VEL_WIN_SHORT (6 ticks, ~25 ms lag)
     *   2 = mid   (12 ticks, ~55 ms)
     *   3 = long  (20 ticks, ~95 ms)
     *
     * Runtime-selectable because it is a PHASE choice and phase is what limits
     * this loop: vel_damp supplies ~78% of the lean command, and with the
     * RoboClaw source leading position by only +77 deg (ideal +90) there is no
     * good vel_scale_stop -- 7 is underdamped, 5 is the optimum, 3.5 pins the
     * lean command at its clamp. Comparing sources needed a rebuild per trial,
     * which is why this is a knob now.
     *
     * The sources are NOT the same scale: enc_vel_mid measured 1.255x
     * vel_claw over a 95 s run (r=0.934), because the RoboClaw's own averaging
     * plus the 40 ms hold attenuates peaks. So vel_scale_stop must be scaled by
     * the same factor when changing this, or the damping GAIN changes too and
     * the experiment tells you nothing. */
    int32_t vel_src;

    /* Corner frequency (Hz) of a first-order low-pass on the VELOCITY DAMPING
     * term only. 0 disables it.
     *
     * The damping term is a derivative, and an unfiltered derivative of a
     * 1-tick-quantised encoder is a noise amplifier. Measured on this bot: the
     * position hold is stable at 0.3 Hz but runs away at ~1.6 Hz, where the
     * RoboClaw velocity estimate's ~100 ms lag has cost 58 deg of phase and the
     * "damping" reinforces instead of opposing. 1.6 Hz is also where the pitch
     * loop's own resonance sits, so it has something to feed.
     *
     * Neither gain nor a faster estimate fixes it -- both were tried:
     *   vel_scale_stop 7   (less gain)  loses the 0.3 Hz damping, wanders
     *   vel_scale_stop 3.5 (more gain)  8.7x runaway, lean pinned at the clamp
     *   vel_src 2 (55 ms lag)           unstable
     *   vel_src 1 (25 ms lag)           worse still -- shorter window, more noise
     * The one thing every result agrees on is that SMOOTHER is better, which is
     * what this is. A 1 Hz corner keeps 96% of the term's authority at 0.3 Hz
     * where it damps, and removes half of it at 1.6 Hz where it does not. */
    float vel_damp_fc;

    /* Hard cap (degrees) on how much lean the velocity damping term alone may
     * command. 0 = unlimited (the original behaviour).
     *
     * The position term is rate-limited by max_angle_rate; vel_damp is
     * subtracted AFTER that limiter and has neither a rate limit nor a cap, so
     * a velocity spike reaches theta_ref in one tick. Measured: velDamp peaks
     * at 1.44 deg in steady hold and hit 5.02 deg during a push-induced
     * runaway. A cap near 2.0 truncates the runaway and leaves normal operation
     * untouched -- which is why this is preferable to lowering the gain, which
     * degrades the hold everywhere to fix behaviour that only occurs on
     * excursions. */
    float vel_damp_max;

    /* ── Integral term on the position hold ──────────────────────────────────
     * pos_ki  : degrees of lean per (tick of error x second). 0 disables.
     * pos_i_max: hard clamp on the integral's contribution, in degrees.
     *
     * The hold is proportional-only, so the ONLY way it can command the standing
     * lean this bot needs (its CG is not over the axle) is to sit off-target:
     * lean = err / scale_d, so 0.5 deg of required lean costs 30 ticks = 1.6 in
     * of permanent offset. Measured three times in one evening at +0.25, -0.09
     * and -0.54 deg, because CG shift, battery position and IMU drift all move
     * it. Chasing it with theta_trim works once and is stale by the next run.
     *
     * The integral absorbs whatever standing lean is required and drives the
     * offset to zero on its own. It is deliberately slow -- it exists to cancel
     * a constant, not to help with disturbances, which is what the proportional
     * and damping terms are for.
     *
     * Anti-windup, all three of which matter on a robot that gets picked up:
     *   - contribution clamped to +/- pos_i_max
     *   - integration STOPS while the lean command is saturated at
     *     max_correction (integrating into a limit is how you get a lurch when
     *     the limit releases)
     *   - reset to zero on disarm, on out-of-bounds, and whenever the target is
     *     re-snapped to the current position */
    float pos_ki;
    float pos_i_max;

    int32_t pos_deadband;    // Ticks of position error inside which the hold
                             // stops PUSHING and applies damping only. Was a
                             // literal 2 in robot.c -- 2.6 mm, far tighter than
                             // anything the operator cares about, so the loop
                             // never rested and hunted around the target. Set
                             // it to roughly half the tolerance you actually
                             // want and the limit cycle loses its driver.
    int32_t hold_after_oob_ms; // position loop held at zero this long after an OOB clear
    int32_t yield_ms;          // velDamp saturated this long -> push yield (0 = off)
    int32_t yield_err_ticks;   // ...AND |enc error| above this (a push, not the hold's own swing)
    float yield_damp_gain;     // damping kept while yielding (fraction)
    int back_to_spot;        // 1 = full zone-based hold (A/B/C/D);
                             // 0 = only correct inside zone_c (loose hold, position hold mode)

    /* ── how the drive stick is interpreted ──────────────────────────────
     *
     * DRIVE_MODE_LEAN (0, the original): the stick sets theta_ref directly, so
     * it commands ACCELERATION. There is no stick position meaning "stop" --
     * centring it commands "stand upright", which does not shed the momentum
     * already there. The operator has to brake manually with reverse stick and
     * judge the reversal by eye.
     *
     * DRIVE_MODE_TARGET (1): the stick advances enc_pos_target at drive_rate,
     * so it commands VELOCITY. Position hold owns theta_ref throughout and lean
     * becomes an output. Centring the stick stops the target advancing; the bot
     * coasts past it, position error builds, and the controller produces the
     * braking lean by itself. Stopping needs no skill.
     */
    int drive_mode;          // 0 = lean (legacy), 1 = position target
    float drive_rate;        // ticks/sec the target advances at full stick
    int32_t runaway_limit;   // max |enc_pos_target - enc_pos| in ticks. Without
                             // this, a blocked or lifted wheel lets the target
                             // run away and the debt discharges violently when
                             // traction returns.

    /* Approach profile: how the bot travels to its position target, whether
     * that is home after a push or a new spot you commanded. The hold chases a
     * carrot that moves toward enc_pos_target at return_rate (ramped by
     * return_accel) and never leads the wheels by more than lead_max. */
    int32_t lead_max;        // ticks; 0 = off (chase home directly)
    float return_rate;       // ticks/s the carrot walks toward home (cruise)
    float return_accel;      // ticks/s^2 the carrot speeds up / slows down at
} pos_config_t;

#define DRIVE_MODE_LEAN   0
#define DRIVE_MODE_TARGET 1

// ============================================================================
// WHEEL & ENCODER PHYSICAL CONSTANTS
// RS-555 brushed DC, 5.2:1 planetary gearbox, Hall effect quadrature encoder
//   Motor:   1,150 RPM no-load @ 12V, stall torque 7.9 kg·cm @ 9.2A
//   Encoder: 28 PPR pre-gearbox → 145.1 PPR at output shaft
//   Wheel:   BaneBots 4-5/8 in = 117.475 mm diameter (was wrongly 155 here)
//
// Change WHEEL_DIAMETER_MM if you swap wheels — everything else recalculates.
// ============================================================================
#define MOTOR_NO_LOAD_RPM 1150.0f                                    // RPM @ 12V no load
#define GEAR_RATIO 5.2f                                              // (1 + 46/11)
#define ENCODER_PPR_MOTOR 28.0f                                      // pulses/rev at motor shaft
#define ENCODER_TICKS_PER_REV 145.1f                                 // PPR at output shaft (GEAR_RATIO * 28)
#define WHEEL_DIAMETER_MM 117.475f                                   // ← change here if you swap wheels
#define WHEEL_CIRCUMFERENCE_MM (WHEEL_DIAMETER_MM * 3.14159265f)     // ~369mm
#define MM_PER_TICK (WHEEL_CIRCUMFERENCE_MM / ENCODER_TICKS_PER_REV) // ~2.54 mm per WHEEL tick (enc_pos is L+R: half that per enc_pos unit)

// Derived QPPS ceiling — theoretical max encoder speed at no-load full throttle
// 1150 RPM / 60 * 145.1 PPR = ~2781 QPPS.  Use ~90% for headroom.
#define QPPS_NO_LOAD ((MOTOR_NO_LOAD_RPM / 60.0f) * ENCODER_TICKS_PER_REV) // ~2781
#define QPPS_RATED 2500                                                    // Conservative working value (~90% of no-load)

// Motor HAL drive modes (mirror of motor_hal_roboclaw.c defines)
#define MOTOR_HAL_MODE_DUTY 0           // Raw PWM duty — no encoder feedback required
#define MOTOR_HAL_MODE_VELOCITY 1       // Closed-loop speed  (MIXEDSPEED,      cmd 37)
#define MOTOR_HAL_MODE_VELOCITY_ACCEL 2 // Closed-loop speed + accel ramp (cmd 40)

// motor_config defaults — override at runtime via set_motor_config IPC
#define MOTOR_HAL_MODE_DEFAULT MOTOR_HAL_MODE_DUTY
#define MOTOR_QPPS_MAX_DEFAULT QPPS_RATED         // 2500 QPPS
#define MOTOR_ACCEL_QPPS_DEFAULT (QPPS_RATED * 2) // 5000 QPPS/s ≈ 0.5 s ramp

/* Per-motor hardware current limit, enforced by the RoboClaw itself.
 *
 * 2.5 A each = 5 A total, which sits under a 6 A fuse with margin. The limit
 * exists because a stalled motor draws V/R_winding with no back-EMF to oppose
 * it, and a bot driving into the floor holds that for as long as the fault
 * lasts — long enough to cook a fuse holder, which is not a transient event a
 * capacitor can absorb. Raise it only after watching real numbers. */
#define MOTOR_MAX_AMPS_DEFAULT 2.5f
#define MOTOR_FRICTION_FF_DEFAULT 0.0f
#define MOTOR_BAUD_DEFAULT 460800

// RoboClaw internal velocity-PID defaults (fixed-point × 65536 on the wire)
// Factory defaults per BasicMicro: Kp=1.0  Ki=0.5  Kd=0.25
// Only active in modes 1 (velocity) and 2 (velocity+accel).
#define MOTOR_CLAW_KP_DEFAULT 1.0f
#define MOTOR_CLAW_KI_DEFAULT 0.5f
#define MOTOR_CLAW_KD_DEFAULT 0.25f

// TODO: these shouldn't be floats
#define MOTOR_ENC_POL_L -1.0f
#define MOTOR_ENC_POL_R -1.0f
#define MOTOR_MOT_POL_L 1.0f
#define MOTOR_MOT_POL_R 1.0f

/**
 * @brief Runtime-tunable RoboClaw drive mode and velocity parameters.
 *
 * mode       — selects the RoboClaw command used by motor_hal_set_both():
 *              0 = raw PWM duty (MIXEDDUTY, cmd 34)
 *              1 = closed-loop velocity (MIXEDSPEED, cmd 37)
 *              2 = closed-loop velocity + acceleration ramp (MIXEDSPEEDACCEL, cmd 40)
 *
 * qpps_max   — top motor speed in encoder pulses/second at ±1.0 normalised output.
 *              Measure with Basic Micro Motion Studio while commanding 100% duty.
 *
 * accel_qpps — acceleration ramp rate (pulses/s²), mode 2 only.
 *              ~2×qpps_max gives a ≈0.5 s ramp; increase for snappier response.
 *
 * pol_l/pol_r — polarity flip per motor (+1.0 or -1.0). Flip if a motor runs
 *              backwards relative to the robot's forward direction.
 *
 * All fields are readable/writable at runtime via the IPC set_motor_config
 * command and persisted by save_pid.
 */
typedef struct
{
    int mode;        // MOTOR_HAL_MODE_DUTY / _VELOCITY / _VELOCITY_ACCEL
    int qpps_max;    // Max encoder speed (pulses/s) at full throttle
    int accel_qpps;  // Acceleration ramp rate (pulses/s²), mode 2 only
    float pol_l;     // Left  motor polarity: +1.0 or -1.0
    float pol_r;     // Right motor polarity: +1.0 or -1.0
    float enc_pol_l; // Left  encoder polarity: +1.0 or -1.0
    float enc_pol_r; // Right encoder polarity: +1.0 or -1.0

    // RoboClaw internal velocity PID — only active in modes 1 and 2.
    float claw_kp;
    float claw_ki;
    float claw_kd;

    // Serial baud rate for the RoboClaw connection on the BBB.
    // Changing this via set_motor_config causes live reconnection.
    int baud;

    // Per-motor current limit in amps, pushed to the RoboClaw at init and
    // whenever set_motor_config changes it. 0 = leave the controller's own
    // setting alone.
    float max_amps;

    // RoboClaw main battery limits in volts (cmd 57), pushed at init, on every
    // change and after every e-stop reset. min: below it the claw flags Main
    // Batt Low. max: over-voltage limit (regen). 0 = leave the claw's own.
    float min_batt_v;
    float max_batt_v;

    // Duty mode only. Fixed duty added in the direction of the command so
    // the motor is driven above its stiction floor from the first tick. In
    // velocity mode the RoboClaw's own loop did this implicitly (and slowly:
    // 200-400 ms of nothing, then a current-limit pulse -- 2026-10-09 ring
    // captures). 0 = off. Not applied to the kick path.
    float friction_ff;
} motor_config_t;

// ============================================================================
// DATA STRUCTURES
// ============================================================================

/**
 * @brief Generic input packet from an external UART source.
 *
 * Wire format (ASCII, newline-terminated):
 *   PKT,<x>,<y>,<conf>\n
 * where x/y are normalised floats (-1..+1) and conf is 0..1.
 *
 * uart_input_get() fills this and returns 1 when fresh data is available.
 */
typedef struct
{
    float x;               // Lateral / steering command  (-1 to +1)
    float y;               // Forward / drive command     (-1 to +1)
    float confidence;      // Source confidence           ( 0 to  1)
    uint64_t timestamp_ns; // rc_nanos_since_boot() at receipt
    int valid;             // 1 = fresh, 0 = stale / no signal
} input_packet_t;

/**
 * @brief PID controller state
 */
typedef struct
{
    float kp, ki, kd;
    float integrator;
    float prev_error;
    float dt;
    float integrator_max;

    // Last computed terms, recorded by pid_update() for telemetry.
    // Telemetry must read these rather than recomputing from kp/ki/integrator:
    // the derivative depends on the previous error, which is overwritten each
    // tick, so it cannot be reconstructed after the fact.
    float last_p_term;
    float last_i_term;
    float last_d_term;
    float last_output;

    // 0 after init/reset: the next pid_update() seeds prev_error from the
    // current error instead of differentiating against 0. See pid_update().
    int primed;

    // Derivative is taken on the MEASUREMENT, not the error. See pid_update().
    float prev_measurement;
} pid_controller_t;

/**
 * @brief Robot operating mode
 */
typedef enum
{
    MODE_IDLE,      // Motors off
    MODE_BALANCE,   // Balance only, no movement
    MODE_EXT_INPUT, // External UART packet drives the bot
    MODE_MANUAL     // Xbox / SBUS controller
} robot_mode_t;

/**
 * @brief Complete robot state
 */
typedef struct
{
    // IMU
    float theta;     // Body pitch angle  (deg)
    float theta_dot; // Body pitch rate   (deg/s)
    float phi;       // Body roll angle   (deg)
    float psi;       // Body yaw angle    (deg)
    float psi_dot;   // Body yaw rate     (deg/s, gyro Z) -- see yaw_gyro_scale

    // Encoders
    int32_t enc_left; // Raw encoder ticks (always updated)
    int32_t enc_right;
    float phi_left;  // Left wheel angle  (deg)
    float phi_right; // Right wheel angle (deg)

    // position hold controller (encoder-tick based)
    int32_t enc_pos;        // Sum of left+right encoder ticks (position)
    int32_t enc_pos_target; // Target tick position (held when stick is centered)
    float enc_velocity;     // Tick velocity (ticks per 100 ms window)
    float enc_velocity_raw; // The candidate NOT in control (see robot.c)
    float enc_vel_lsq_mid;  // candidate: mid window,  logged only
    float enc_vel_lsq_long; // candidate: long window, logged only
    int enc_vel_reset;      // Set to 1 by ipc_server after zero_encoders; cleared by robot.c

    // Legacy degree-based position (kept for telemetry)
    float pos;          // avg wheel angle (deg)
    float pos_setpoint; // position setpoint (deg) — unused when position enabled

    // Control references
    float theta_ref;    // Desired body angle  (deg)
    float pose_lean;    // Commanded lean for observation (deg). DISTINCT from
                        // theta_offset: theta_offset defines where upright IS,
                        // pose_lean deliberately leans AWAY from upright so you
                        // can watch the bot creep at a known angle. Ramped in and
                        // out at max_angle_rate; cleared on disarm.
    float theta_offset; // Balance point trim  (deg) — tunable from iPhone
    float yaw;          // Heading target, degrees of phi_diff (was 'steering')

    // steering latch — when the drive stick returns to centre, steering holds
    // the phi_diff at that moment rather than fighting back to zero.
    float steering_latch; // phi_diff value latched at stick-centre transition
    int yaw_latched; // 1 = latch is active (stick centred), 0 = driving

    // External UART input (used only in MODE_EXT_INPUT)
    input_packet_t ext_input;

    // position hold controller internal signals (for telemetry)
    float pos_correction; // lean angle from position error (deg)
    float pos_vel_damp;       // lean angle from velocity damping (deg)
    float pos_i_term;         // lean angle from the integral (deg)
    float pos_output; // final rate-limited, clamped correction injected (deg)
    float pos_scale;   // zone divisor used this tick (0 = deadband, no correction).
                             // position hold is gain-scheduled, so "which zone am I in" is the
                             // closest thing it has to a gain — log it explicitly.

    robot_mode_t mode;
    int trying;
    int armed;         // 0 = disarmed, 1 = armed
    int estop_latched; // 1 = RoboClaw estop latched, needs WriteNVM reset
} robot_state_t;

// ============================================================================
// GLOBAL STATE (defined in robot.c)
// ============================================================================

extern robot_state_t state;
extern rc_mpu_data_t mpu_data;
extern pid_controller_t pitch_pid;
extern pid_controller_t yaw_pid;
extern debug_config_t g_debug_config;
extern telemetry_data_t g_telemetry_data;
extern pos_config_t g_pos_config;
extern motor_config_t g_motor_config;
// Mirrors robot_config_t.arm_at_boot -- robot_config_apply() copies it in,
// robot_run()'s main loop consumes it once on its first iteration (after
// the DMP thread has real theta data, not before), then it's inert until
// the next restart. set_arm_at_boot persists the preference immediately.
extern int g_arm_at_boot;

// The one out-of-bounds angle (degrees) that both imu_interrupt()'s actuation
// gate and robot_run()'s hard motor-cutoff read -- see robot.c. Mirrors
// robot_config_t.oob_angle_deg; set_oob_angle applies and persists it
// immediately, unlike arm_at_boot which only takes effect on next boot.
extern float g_oob_angle_deg;
/* Re-engage hysteresis. The cut is at oob_angle_deg; coming back is not.
 * Every OOB clear in the 10-07/10-08 captures happened at 12 deg with the
 * body moving 30-76 deg/s, and the loop grabbed it mid-swing: with 0.3 s of
 * actuator lag that is an overshoot to the far side, which is why standing it
 * up needs a hand on it. Motors come back only when |angle| < reengage_deg
 * AND |rate| < reengage_rate: lift it near upright, hold it still for a
 * moment, it takes over from a calm start. st_oob logs 1 for the whole cut
 * including the wait. Kick assist is unchanged (its window is above oob). */
#define REENGAGE_DEG_DEFAULT 6.0f
#define REENGAGE_RATE_DEFAULT 30.0f
extern float g_reengage_deg;
extern float g_reengage_rate;
extern volatile int g_oob_cut; /* 1 = motors cut (OOB or waiting to re-engage) */
/* Steering-loop derivative source. 0 = difference the encoder heading (the
 * original, quantised, jittery path). Nonzero = gyro Z * this, in phi_diff
 * deg/s. Sign included. See YAW_GYRO_SCALE_DEFAULT. */
extern float g_yaw_gyro_scale;
extern float g_yaw_max_authority;
extern float g_yaw_max_authority_turn;
extern float g_yaw_turn_ff;
extern float g_yaw_taper_start;
/* Dashboard yaw nudge: moves the heading target robot.c integrates the stick
 * into. Writing state.yaw directly was overwritten on the next tick whenever
 * the transmitter was on (state.yaw = yaw_target every tick). */
void robot_nudge_yaw(float delta_deg);
extern int g_pitch_d_src;
extern float g_pitch_cf_tau;

/* Stand-up kick. See KICK_ASSIST_DEFAULT. g_kick_request is the dashboard's
 * hold-to-kick: -1 / 0 / +1, set by IPC, cleared when the kick ends. */
extern int g_kick_assist;
extern float g_kick_max_deg;
extern float g_kick_duty;
extern int g_kick_timeout_ms;
extern volatile int g_kick_request;
extern volatile uint64_t g_kick_request_us;   /* when it was last refreshed */
/* A held kick must be REPEATED by the sender at least this often or it is
 * treated as released. Deadman: a dropped socket or a closed laptop lid stops
 * the wheels instead of latching them on. */
#define KICK_REQUEST_STALE_US 300000ULL

/* Why a held kick did nothing. Every one of these used to be a silent return,
 * which made a refused kick indistinguishable from an unwired button. */
typedef enum {
    KICK_BLOCK_NONE = 0,   /* allowed, or nobody is asking */
    KICK_BLOCK_DISABLED,   /* kick_assist is off in robot.conf */
    KICK_BLOCK_DISARMED,   /* not armed */
    KICK_BLOCK_IMU,        /* IMU stale: no angle to trust */
    KICK_BLOCK_UPRIGHT,    /* inside oob_angle_deg — the balance loop has it */
    KICK_BLOCK_TOO_FAR,    /* past kick_max_deg — lying down, a kick throws it */
    KICK_BLOCK_RECENTRE,   /* previous kick timed out; release and retry */
} kick_block_t;

extern kick_block_t g_kick_block;

/* Non-zero only while a sanctioned kick is being written to the motors; the
 * motion gate reads it to allow that one motion outside the balance window. */
extern volatile int g_kick_motion;
extern float g_kick_amps;
/* Park and soft landing (robot.c, 2026-12-08). Live via set_park; not persisted. */
extern volatile int g_park_request;  /* {"type":"park"} */
extern int g_park_state;             /* 0 idle, 1 tipping, 2 lowering */
extern int g_stand_sign;             /* learned stand side, 0 = unknown */
extern float g_stand_deg;
extern float g_land_kd, g_land_max_duty, g_park_tip_deg;
extern float g_land_rate_k, g_land_min_rate, g_land_brake;
extern int g_land_brake_ms;
extern float g_kick_brake_damp;
extern int g_kick_hold_ms;

static inline const char *kick_block_text(kick_block_t b)
{
    switch (b)
    {
    case KICK_BLOCK_DISABLED: return "kick_assist off";
    case KICK_BLOCK_DISARMED: return "not armed";
    case KICK_BLOCK_IMU:      return "IMU stale";
    case KICK_BLOCK_UPRIGHT:  return "upright — inside the OOB angle";
    case KICK_BLOCK_TOO_FAR:  return "past kick_max_deg";
    case KICK_BLOCK_RECENTRE: return "release and retry";
    default:                  return "";
    }
}
/* Set when theta stops changing; blocks actuation. See robot.c. */
extern volatile int g_imu_stale;

// ============================================================================
// PID (pid.c)
// ============================================================================

void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float dt);
float pid_update(pid_controller_t *pid, float setpoint, float measurement);
/* Same loop, but the derivative comes from a rate you measured instead of
 * being differenced out of `measurement`. For a quantised measurement with a
 * clean rate sensor beside it -- see YAW_GYRO_SCALE_DEFAULT above. `rate` is
 * d(measurement)/dt in measurement units per second. */
float pid_update_rate(pid_controller_t *pid, float setpoint, float measurement,
                      float rate);
void pid_reset(pid_controller_t *pid);
void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd);

// ============================================================================
// GENERIC UART INPUT (uart_input.c)
// ============================================================================

/**
 * @brief Open a UART and start the background reader thread.
 *
 * @param device      e.g. "/dev/ttyO1"
 * @param baud        e.g. 115200
 * @param timeout_ms  Age after which a packet is marked stale
 * @return 0 on success, -1 on error
 */
int uart_input_init(const char *device, int baud, int timeout_ms);
int uart_input_get(input_packet_t *pkt); // 1=valid, 0=stale

/* ── Pi drive (pi_drive.c) ─────────────────────────────────────────────
 * Drive commands proposed by the Raspberry Pi over robot-link. Same units as
 * the SBUS stick: x = turn (-1..1, + = right), y = drive (-1..1, + = forward).
 * robot.c decides every tick whether they are used; see pi_drive.c. */
#define PI_DRIVE_TTL_MIN_MS 50
#define PI_DRIVE_TTL_MAX_MS 1000

typedef enum
{
    PI_DRIVE_DISARMED = 0,
    PI_DRIVE_GATE_CLOSED,
    PI_DRIVE_STICK,
    PI_DRIVE_NO_COMMAND,
    PI_DRIVE_APPLYING
} pi_drive_state_t;

void pi_drive_set(float x, float y, int ttl_ms);   /* IPC thread           */
void pi_drive_set_hud(float x, float y, int ttl_ms); /* dashboard pad; outranks the Pi while fresh */
int pi_drive_get(float *x, float *y);              /* 1 = fresh command    */
void pi_drive_set_gate(int open);
int pi_drive_gate(void);
void pi_drive_set_state(pi_drive_state_t s);       /* control loop, per tick */
/* Pure: who drives this tick. Stick values are the deadbanded
 * sbus_get_drive()/sbus_get_turn() (0 when no transmitter). */
pi_drive_state_t pi_drive_decide(int armed, int gate, float stick_drive,
                                 float stick_turn, int pi_fresh);
pi_drive_state_t pi_drive_state(void);
const char *pi_drive_state_name(pi_drive_state_t s);
void uart_input_cleanup(void);

// ============================================================================
// ROBOT CONTROL (robot.c)
// ============================================================================

int robot_init(void);
void robot_run(void);
void robot_cleanup(void);

/* Zero the steering loop's heading target, latch and integral. Must be called
 * whenever phi_left/phi_right are reset, because the steering measurement is
 * derived from them -- see robot_reset_heading() in robot.c. */
void robot_reset_heading(void);

// ============================================================================
// IPC SERVER (ipc_server.c)
// ============================================================================

int ipc_server_init(void);
void ipc_server_cleanup(void);

/* The stream is split into three messages rather than one combined packet:
 *
 *   telemetry  dynamic state (imu, encoders, controllers, motors). Sent at
 *              rates.pid_states.
 *   rc         raw + decoded SBUS. Sent at rates.rc, which is much higher --
 *              the receiver produces a frame every ~7 ms, so bundling this
 *              into the 10 Hz telemetry packet threw away 13 of every 14
 *              samples and no amount of client-side work could recover them.
 *   config     motor_config / pos_config / sbus_config. These only change on
 *              command, so they are sent on connect and on change instead of
 *              being retransmitted in every packet.
 *
 * All three are newline-terminated JSON objects carrying a "type" field, on the
 * same socket. A reader must dispatch on "type" and ignore types it does not
 * know, so this can be extended without breaking existing clients. */
void ipc_broadcast_telemetry(void);
void ipc_broadcast_rc(void);
void ipc_broadcast_config(void);

/* Mark the config packet as needing a resend. Call from anywhere that changes
 * motor_config, pos_config or sbus_config. Cheap -- sets a flag; the control
 * loop does the send via ipc_broadcast_config_if_dirty(). */
void ipc_config_touch(void);

/* 100 Hz history: robot.c ring_tick() appends every control tick to
 * /dev/shm/bbot_ring_{0,1}.csv (served as /bbot_ring.csv). The old one-shot /
 * free looplog was removed: its dump wrote ~900 KB inside the control loop. */
void ipc_broadcast_config_if_dirty(void);

/* Worst telemetry-drop count across connected clients. Reported in the
 * telemetry packet so a stalled bridge is visible as a number rather than
 * inferred from gaps in a graph. */
unsigned long ipc_get_tx_drops(void);

// ============================================================================
// TELEMETRY (telemetry.c)
// ============================================================================

int telemetry_init(void);
void telemetry_update(void);
void telemetry_get_config_description(char *buf, size_t size);
void telemetry_print_summary(void);

// ============================================================================
// PID CONFIG FILE (pid_config.c)
// ============================================================================

/* robot_config_t is defined below, after imu_offsets_t. */

// ============================================================================
// POSITION CONTROLLER CONFIG (pid_config.c)
// ============================================================================

/**
 * @brief Apply a pos_config_t to the global g_pos_config.
 * Called from IPC set_pos_config handler and on startup.
 */
void pos_config_apply(const pos_config_t *cfg);

/**
 * @brief Populate *cfg from the current g_pos_config values.
 * Used by save_pid to persist position params alongside PID gains.
 */

/**
 * @brief Save pos_config to file (appended section in pidconfig.txt).
 */

/**
 * @brief Load pos_config from file, or fill defaults if section absent.
 */

// ============================================================================
// MOTOR CONFIG (pid_config.c)
// ============================================================================

/** @brief Apply a motor_config_t to the global g_motor_config. */
void motor_config_apply(const motor_config_t *cfg);

/** @brief Populate *cfg from the current g_motor_config values. */

/** @brief Save motor_config to file (appended section in pidconfig.txt). */

/** @brief Load motor_config from file, or fill defaults if section absent. */

// ============================================================================
// XBOX CONTROLLER (input_xbox.c)
// ============================================================================

int xbox_init(const char *device);
int xbox_update(void);
float xbox_get_drive(void);
float xbox_get_turn(void);
int xbox_get_arm_button(void);
void xbox_cleanup(void);

// ============================================================================
// SBUS INPUT (input_sbus.c)
// ============================================================================

int sbus_init(const char *device);
int sbus_update(void);
void sbus_cleanup(void);
float sbus_get_drive(void);
float sbus_get_turn(void);
int sbus_get_arm(void);
int sbus_get_kill(void);
int sbus_get_speed_mode(void);
bool sbus_get_failsafe(void);
bool sbus_is_connected(void);
bool sbus_drive_armed(void);
float sbus_get_aux1(void);
float sbus_get_aux2(void);
int sbus_get_sw_c(void);
int sbus_get_sw_e(void);
bool sbus_get_sw_f(void);
uint16_t sbus_get_channel_raw(int ch);
float sbus_get_channel_float(int ch);

// ============================================================================
// IMU ORIENTATION (fixed for BeagleBone Blue mounted vertically)
//
// BBB axes when bot stands upright:
//   +X = down, +Z = forward, +Y = left
//
// Balance axis: forward/back lean = rotation around Y = TB_ROLL_Y
// Upright resting angle stored as pitch_offset (radians, set via zero_imu).
//
// theta (deg) = (TB_ROLL_Y - pitch_offset) * RAD_TO_DEG
// ============================================================================

typedef struct
{
    float pitch_offset;     // angle when upright (degrees)
    float yaw_offset;       // yaw at heading zero (degrees)
    float pitch_dot_offset; // gyro Y bias (deg/s) — corrects constant drift
    int pitch_axis;         // gravity axis for pitch: 0=X  1=Y(default)  2=Z
} imu_offsets_t;

/**
 * @brief Which SBUS channels drive the robot, and how hard.
 *
 * Channel numbers are 1-based, matching what the transmitter displays.
 *
 * drive_scale exists because MAX_THETA_REF is 17 degrees: at full stick the
 * bot commands a 17-degree lean, which on this chassis is enough to throw
 * itself over before the balance loop can catch it. Scale it right down while
 * learning the machine.
 *
 * require_center is the important one. A ratcheted throttle stick (CH3) rests
 * at the BOTTOM of its travel, not the middle — read as a bipolar command that
 * is full reverse. With this set, drive stays at zero until the channel has
 * been seen near centre at least once since the link came up, so the bot
 * cannot lurch the instant the receiver binds.
 */
typedef struct
{
    int drive_channel;   /* 1-based. CH2 (Ele) springs back; CH3 (Thr) stays put */
    int turn_channel;    /* 1-based. Normally CH1 (Ail)                          */
    float drive_scale;   /* multiplies the normalised stick, 0..1                */
    float turn_scale;
    int drive_invert;    /* 1 = stick forward gives positive drive               */
    int turn_invert;
    float turn_rate;     /* deg of wheel-differential per second at full stick.
                          * The steering loop tracks phi_diff = (phi_R - phi_L)/2
                          * in degrees, so this is a rate in those units, NOT a
                          * chassis yaw rate. A full chassis spin is roughly
                          * (wheelbase/wheel_circumference) * 360 of phi_diff. */
    float deadband;      /* fraction of half-travel treated as centre            */
    int require_center;  /* 1 = refuse drive until the stick has been centred    */
} sbus_config_t;

extern sbus_config_t g_sbus_config;

typedef struct
{
    float kp, ki, kd;
} pid_gains_t;

/* Two gain sets, one per actuator mode. The loop output means different
 * things in each: a fraction of qpps_max (a speed) in modes 1/2, a fraction
 * of full PWM (a voltage) in mode 0, so a number tuned for one is wrong by a
 * factor of several in the other. [motor] mode selects which set is live;
 * the other is stored untouched and written back unchanged on save. Seed
 * values for the duty set are starting points, not tuned. */
#define PITCH_DUTY_KP_DEFAULT 0.25f
#define PITCH_DUTY_KI_DEFAULT 0.05f
#define PITCH_DUTY_KD_DEFAULT 0.03f
#define YAW_DUTY_KP_DEFAULT 0.02f
#define YAW_DUTY_KI_DEFAULT 0.0f
#define YAW_DUTY_KD_DEFAULT 0.0f
extern pid_gains_t g_gains_pitch_vel, g_gains_yaw_vel;   /* modes 1, 2 */
extern pid_gains_t g_gains_pitch_duty, g_gains_yaw_duty; /* mode 0      */
/* Copy the live PID gains into the set that belongs to g_motor_config.mode. */
void robot_gains_store_live(void);
/* Load the set for `mode` into the live PIDs (resets their state). */
void robot_gains_select(int mode);

/**
 * @brief Everything tunable on the robot, in one struct backed by one file.
 *
 * Supersedes pid_config_file_t + pos_config_t + motor_config_t + imu_offsets_t
 * being loaded and saved independently from two files in three formats. See
 * robot_config.c for why that arrangement could not be made safe.
 */
typedef struct
{
    pid_gains_t pitch;    /* velocity-mode set (modes 1, 2); [pitch] in robot.conf */
    pid_gains_t yaw;        /* velocity-mode set; [yaw]                             */
    pid_gains_t pitch_duty; /* duty-mode set (mode 0); [pitch_duty]                 */
    pid_gains_t yaw_duty;   /* duty-mode set; [yaw_duty]                            */
    pos_config_t position;  /* was position — zone-scheduled hold, NOT a PID    */
    motor_config_t motor;
    imu_offsets_t imu;
    sbus_config_t sbus;
    float theta_trim;       /* was balance_angle; applied as state.theta_offset */
    float yaw_gyro_scale;   /* 0 = yaw D from encoders; else gyro Z, scaled+signed */
    float yaw_max_authority; /* mixer cap on |yaw_output|, see YAW_MAX_AUTHORITY_DEFAULT */
    float yaw_max_authority_turn; /* cap while a turn is commanded */
    float yaw_turn_ff;      /* differential duty per unit of stick/Pi x while held */
    float yaw_taper_start;  /* |balance_output| where the yaw cap starts shrinking */
    int pitch_d_src;        /* 0 = differenced angle, 1 = gyro rate (PITCH_D_SRC_DEFAULT) */
    float pitch_cf_tau;     /* s, gyro/DMP complementary filter; 0 = DMP only */
    int kick_assist;        /* 1 = allow the stand-up kick (see KICK_* below)    */
    float kick_max_deg;     /* assist refuses above this |theta - trim|          */
    float kick_duty;        /* duty it drives at, both wheels, same sign         */
    int kick_timeout_ms;    /* longest single kick before it insists on a recentre */
    float kick_amps;        /* per-motor current limit while kicking; 0 = claw's own */
    int arm_at_boot;        /* 1 = auto-arm on startup instead of waiting for ARM */
    float oob_angle_deg;    /* hard safety cutoff -- see g_oob_angle_deg */
    float reengage_deg;     /* after a cut, motors return only inside this angle... */
    float reengage_rate;    /* ...and below this |pitch rate| (deg/s). 0 = old behaviour */
} robot_config_t;

void robot_config_defaults(robot_config_t *c);
int robot_config_load(const char *path, robot_config_t *c);
int robot_config_save(const char *path, const robot_config_t *c);
void robot_config_get_current(robot_config_t *c);
void robot_config_apply(const robot_config_t *c);

/** Snapshot every live global and rewrite the whole file. The only way to save. */
int robot_config_save_current(const char *path);

/** The path save_current() writes when given NULL — also the file the dashboard
 *  downloads with get_conf. */
const char *robot_config_default_path(void);

/** Load robot.conf, or build it from the legacy pidconfig.txt + IMU file once. */
int robot_config_load_or_migrate(const char *path, robot_config_t *c);


typedef struct
{
    float pitch, yaw, roll;
    float pitch_dot, yaw_dot, roll_dot;
    float accel_x, accel_y, accel_z;
} imu_transform_t;

extern imu_offsets_t g_imu_offsets;

typedef struct
{
    bool pitch;
    bool position;
    bool yaw;
} controller_enables_t;
extern controller_enables_t g_controllers;

void imu_offsets_calibrate(const rc_mpu_data_t *raw, imu_offsets_t *offsets);
void imu_apply_transform(const rc_mpu_data_t *raw, imu_transform_t *out,
                         const imu_offsets_t *offsets);

// ============================================================================
// UTILITY MACROS
// ============================================================================

#ifndef rc_saturate_float
#define rc_saturate_float(val, mn, mx) \
    do                                 \
    {                                  \
        if (*(val) < (mn))             \
            *(val) = (mn);             \
        else if (*(val) > (mx))        \
            *(val) = (mx);             \
    } while (0)
#endif

#ifndef DEG_TO_RAD
#define DEG_TO_RAD (M_PI / 180.0)
#endif
#ifndef RAD_TO_DEG
#define RAD_TO_DEG (180.0 / M_PI)
#endif

#endif /* BALANCE_BOT_H */