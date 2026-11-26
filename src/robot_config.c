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
 * @file robot_config.c
 * @brief Single sectioned key=value config for every tunable on the robot.
 *
 * Replaces two files and four half-overlapping writers:
 *
 *   pidconfig.txt            positional lines + ad-hoc "# pos_config" section
 *   /etc/balance_bot_imu.conf   separate file, separate format, separate loader
 *
 * The positional format was actively dangerous — line 3 was the balance gains
 * and line 4 the steering gains, so deleting the unused D2 line was load-bearing
 * and inserting anything shifted every gain below it. Nothing in the file said so.
 *
 * The old writers were worse. pid_config_save() opened "w" and truncated;
 * pos_config_save() and motor_config_save() opened "a" and appended. They only
 * produced a correct file when called as that exact triple, in that exact order.
 * Call pos_config_save() on its own — as the set_pos_config IPC handler does —
 * and you appended a second [position] block on every write, forever.
 *
 * So: one struct, one reader, one writer. robot_config_save_current() snapshots
 * every live global and rewrites the whole file atomically. There is no way to
 * write a partial file and no way for two sections to disagree.
 */

#include "balance_bot.h"
#include "debug_config.h"
#include "motor_hal.h"   /* motor_config_apply pushes max_amps to the controller */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>

#define ROBOT_CONFIG_DEFAULT "robot.conf"

/* Files we migrate from, once, if robot.conf is absent. */
#define LEGACY_PID_FILE "pidconfig.txt"
#define LEGACY_IMU_FILE "/etc/balance_bot_imu.conf"
#define LEGACY_IMU_FILE_BACKUP "/home/debian/balance_bot_imu.conf"

/* ── helpers ──────────────────────────────────────────────────────────────── */

static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t')
        s++;
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r' || e[-1] == '\n'))
        *--e = '\0';
    return s;
}

/** Case-insensitive compare, so [Pitch] and [pitch] both work. */
static int ieq(const char *a, const char *b)
{
    for (; *a && *b; a++, b++)
    {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
        if (ca != cb)
            return 0;
    }
    return *a == *b;
}

void robot_config_defaults(robot_config_t *c)
{
    memset(c, 0, sizeof(*c));

    c->pitch.kp = PITCH_KP;
    c->pitch.ki = PITCH_KI;
    c->pitch.kd = PITCH_KD;
    c->yaw.kp = YAW_KP;
    c->yaw.ki = YAW_KI;
    c->yaw.kd = YAW_KD;
    c->pitch_duty.kp = PITCH_DUTY_KP_DEFAULT;
    c->pitch_duty.ki = PITCH_DUTY_KI_DEFAULT;
    c->pitch_duty.kd = PITCH_DUTY_KD_DEFAULT;
    c->yaw_duty.kp = YAW_DUTY_KP_DEFAULT;
    c->yaw_duty.ki = YAW_DUTY_KI_DEFAULT;
    c->yaw_duty.kd = YAW_DUTY_KD_DEFAULT;
    c->yaw_gyro_scale = YAW_GYRO_SCALE_DEFAULT;
    c->yaw_max_authority = YAW_MAX_AUTHORITY_DEFAULT;
    c->yaw_max_authority_turn = YAW_MAX_AUTHORITY_TURN_DEFAULT;
    c->yaw_turn_ff = YAW_TURN_FF_DEFAULT;
    c->yaw_taper_start = YAW_TAPER_START_DEFAULT;
    c->pitch_d_src = PITCH_D_SRC_DEFAULT;
    c->kick_assist = KICK_ASSIST_DEFAULT;
    c->kick_max_deg = KICK_MAX_DEG_DEFAULT;
    c->kick_duty = KICK_DUTY_DEFAULT;
    c->kick_timeout_ms = KICK_TIMEOUT_MS_DEFAULT;
    c->kick_amps = KICK_AMPS_DEFAULT;

    c->imu.pitch_offset = 0.0f;
    c->imu.yaw_offset = 0.0f;
    c->imu.pitch_dot_offset = 0.0f;
    c->imu.pitch_axis = 1;
    c->theta_trim = 0.0f;
    c->arm_at_boot = 0;   /* off by default -- must be explicitly ticked */
    c->oob_angle_deg = 15.0f;   /* matches robot.c's compiled-in default */
    c->reengage_deg = REENGAGE_DEG_DEFAULT;
    c->reengage_rate = REENGAGE_RATE_DEFAULT;

    c->position.zone_a = POS_ZONE_A_DEFAULT;
    c->position.zone_b = POS_ZONE_B_DEFAULT;
    c->position.zone_c = POS_ZONE_C_DEFAULT;
    c->position.scale_a = POS_SCALE_A_DEFAULT;
    c->position.scale_b = POS_SCALE_B_DEFAULT;
    c->position.scale_c = POS_SCALE_C_DEFAULT;
    c->position.scale_d = POS_SCALE_D_DEFAULT;
    c->position.vel_scale_stop = POS_VEL_SCALE_STOP_DEFAULT;
    c->position.vel_src = POS_VEL_SRC_DEFAULT;
    c->position.vel_damp_fc = POS_VEL_DAMP_FC_DEFAULT;
    c->position.vel_damp_max = POS_VEL_DAMP_MAX_DEFAULT;
    c->position.pos_ki = POS_KI_DEFAULT;
    c->position.pos_i_max = POS_I_MAX_DEFAULT;
    c->position.vel_scale_move = POS_VEL_SCALE_MOVE_DEFAULT;
    c->position.vel_scale_turning = POS_VEL_SCALE_TURNING_DEFAULT;
    c->position.stopped_vel = POS_STOPPED_VEL_DEFAULT;
    c->position.pos_deadband = POS_DEADBAND_DEFAULT;
    c->position.max_correction = POS_MAX_CORRECTION_DEFAULT;
    c->position.max_angle_rate = POS_MAX_ANGLE_RATE_DEFAULT;
    c->position.back_to_spot = POS_BACK_TO_SPOT_DEFAULT;
    c->position.hold_after_oob_ms = POS_HOLD_AFTER_OOB_MS_DEFAULT;
    c->position.yield_ms = POS_YIELD_MS_DEFAULT;
    c->position.yield_damp_gain = POS_YIELD_DAMP_GAIN_DEFAULT;
    c->position.yield_err_ticks = POS_YIELD_ERR_TICKS_DEFAULT;
    c->position.drive_mode = POS_DRIVE_MODE_DEFAULT;
    c->position.drive_rate = POS_DRIVE_RATE_DEFAULT;
    c->position.runaway_limit = POS_RUNAWAY_LIMIT_DEFAULT;
    c->position.lead_max = POS_LEAD_MAX_DEFAULT;
    c->position.drive_lead_max = POS_DRIVE_LEAD_MAX_DEFAULT;
    c->position.return_rate = POS_RETURN_RATE_DEFAULT;
    c->position.return_accel = POS_RETURN_ACCEL_DEFAULT;

    c->motor.mode = MOTOR_HAL_MODE_DEFAULT;
    c->motor.qpps_max = MOTOR_QPPS_MAX_DEFAULT;
    c->motor.accel_qpps = MOTOR_ACCEL_QPPS_DEFAULT;
    c->motor.max_amps = MOTOR_MAX_AMPS_DEFAULT;
    c->motor.friction_ff = MOTOR_FRICTION_FF_DEFAULT;
    c->motor.duty_ref_v = MOTOR_DUTY_REF_V_DEFAULT;
    c->motor.min_batt_v = 0.0f;   /* 0 = leave the RoboClaw's own */
    c->motor.max_batt_v = 0.0f;
    c->motor.pol_l = 1.0f;
    c->motor.pol_r = 1.0f;
    c->motor.enc_pol_l = 1.0f;
    c->motor.enc_pol_r = 1.0f;
    c->motor.claw_kp = 0.0f;
    c->motor.claw_ki = 0.0f;
    c->motor.claw_kd = 0.0f;
    c->motor.baud = 460800;

    /* Deliberately gentle. MAX_THETA_REF is 17 deg; at scale 1.0 a full stick
     * asks for a 17 deg lean, which throws this chassis over. */
    c->sbus.drive_channel = 2;
    c->sbus.turn_channel = 1;
    c->sbus.drive_scale = 0.25f;
    c->sbus.turn_scale = 1.0f;
    c->sbus.turn_rate = 60.0f;
    c->sbus.drive_invert = 1;
    c->sbus.turn_invert = 0;
    c->sbus.deadband = 0.03f;
    c->sbus.require_center = 1;
}

/* ── read ─────────────────────────────────────────────────────────────────── */

int robot_config_load(const char *path, robot_config_t *c)
{
    if (!path)
        path = ROBOT_CONFIG_DEFAULT;

    FILE *f = fopen(path, "r");
    if (!f)
        return -1;

    char line[256], section[32] = "";
    int n = 0;

    while (fgets(line, sizeof(line), f))
    {
        char *s = trim(line);
        if (!*s || *s == '#' || *s == ';')
            continue;

        if (*s == '[')
        {
            char *end = strchr(s, ']');
            if (end)
            {
                *end = '\0';
                snprintf(section, sizeof(section), "%s", trim(s + 1));
            }
            continue;
        }

        char *eq = strchr(s, '=');
        if (!eq)
            continue;
        *eq = '\0';
        char *key = trim(s);
        char *val = trim(eq + 1);
        if (!*key || !*val)
            continue;
        float fv = strtof(val, NULL);
        n++;

#define KEY(k) (ieq(key, k))
        /* Section names changed with the controller rename. Old files are still
         * read, because refusing them would silently drop a hand-tuned gain set
         * back to compiled defaults -- the exact failure this file exists to
         * prevent. New files are written with the new names. */
        if (ieq(section, "pitch") || ieq(section, "balance"))
        {
            if (KEY("kp")) c->pitch.kp = fv;
            else if (KEY("ki")) c->pitch.ki = fv;
            else if (KEY("kd")) c->pitch.kd = fv;
            else if (KEY("d_src")) c->pitch_d_src = (int)fv;
        }
        else if (ieq(section, "pitch_duty"))
        {
            if (KEY("kp")) c->pitch_duty.kp = fv;
            else if (KEY("ki")) c->pitch_duty.ki = fv;
            else if (KEY("kd")) c->pitch_duty.kd = fv;
        }
        else if (ieq(section, "yaw_duty"))
        {
            if (KEY("kp")) c->yaw_duty.kp = fv;
            else if (KEY("ki")) c->yaw_duty.ki = fv;
            else if (KEY("kd")) c->yaw_duty.kd = fv;
        }
        else if (ieq(section, "yaw") || ieq(section, "steering"))
        {
            if (KEY("kp")) c->yaw.kp = fv;
            else if (KEY("ki")) c->yaw.ki = fv;
            else if (KEY("kd")) c->yaw.kd = fv;
            else if (KEY("gyro_scale")) c->yaw_gyro_scale = fv;
            else if (KEY("max_authority")) c->yaw_max_authority = fv;
            else if (KEY("max_authority_turn")) c->yaw_max_authority_turn = fv;
            else if (KEY("turn_ff")) c->yaw_turn_ff = fv;
            else if (KEY("taper_start")) c->yaw_taper_start = fv;
        }
        else if (ieq(section, "imu"))
        {
            if (KEY("pitch_offset")) c->imu.pitch_offset = fv;
            else if (KEY("yaw_offset")) c->imu.yaw_offset = fv;
            else if (KEY("pitch_dot_offset")) c->imu.pitch_dot_offset = fv;
            else if (KEY("pitch_axis")) c->imu.pitch_axis = (int)fv;
            else if (KEY("theta_trim")) c->theta_trim = fv;
        }
        else if (ieq(section, "position"))
        {
            if (KEY("zone_a")) c->position.zone_a = (int32_t)fv;
            else if (KEY("zone_b")) c->position.zone_b = (int32_t)fv;
            else if (KEY("zone_c")) c->position.zone_c = (int32_t)fv;
            else if (KEY("scale_a")) c->position.scale_a = fv;
            else if (KEY("scale_b")) c->position.scale_b = fv;
            else if (KEY("scale_c")) c->position.scale_c = fv;
            else if (KEY("scale_d")) c->position.scale_d = fv;
            else if (KEY("vel_scale_stop")) c->position.vel_scale_stop = fv;
            else if (KEY("vel_src")) c->position.vel_src = (int32_t)fv;
            else if (KEY("vel_damp_fc")) c->position.vel_damp_fc = fv;
            else if (KEY("vel_damp_max")) c->position.vel_damp_max = fv;
            else if (KEY("pos_ki")) c->position.pos_ki = fv;
            else if (KEY("pos_i_max")) c->position.pos_i_max = fv;
            else if (KEY("vel_scale_move")) c->position.vel_scale_move = fv;
            else if (KEY("vel_scale_turning")) c->position.vel_scale_turning = fv;
            else if (KEY("stopped_vel")) c->position.stopped_vel = (int32_t)fv;
            else if (KEY("pos_deadband")) c->position.pos_deadband = (int32_t)fv;
            else if (KEY("hold_after_oob_ms")) c->position.hold_after_oob_ms = (int32_t)fv;
            else if (KEY("yield_ms")) c->position.yield_ms = (int32_t)fv;
            else if (KEY("yield_damp_gain")) c->position.yield_damp_gain = fv;
            else if (KEY("yield_err_ticks")) c->position.yield_err_ticks = (int32_t)fv;
            else if (KEY("max_correction")) c->position.max_correction = fv;
            else if (KEY("max_angle_rate")) c->position.max_angle_rate = fv;
            else if (KEY("back_to_spot")) c->position.back_to_spot = (int)fv;
            else if (KEY("drive_mode")) c->position.drive_mode = (int)fv;
            else if (KEY("drive_rate")) c->position.drive_rate = fv;
            else if (KEY("runaway_limit")) c->position.runaway_limit = (int32_t)fv;
            else if (KEY("lead_max")) c->position.lead_max = (int32_t)fv;
            else if (KEY("drive_lead_max")) c->position.drive_lead_max = (int32_t)fv;
            else if (KEY("return_rate")) c->position.return_rate = fv;
            else if (KEY("return_accel")) c->position.return_accel = fv;
        }
        else if (ieq(section, "system"))
        {
            if (KEY("arm_at_boot")) c->arm_at_boot = (int)fv;
            else if (KEY("kick_assist")) c->kick_assist = (int)fv;
            else if (KEY("kick_max_deg")) c->kick_max_deg = fv;
            else if (KEY("kick_duty")) c->kick_duty = fv;
            else if (KEY("kick_timeout_ms")) c->kick_timeout_ms = (int)fv;
            else if (KEY("kick_amps")) c->kick_amps = fv;
            else if (KEY("oob_angle_deg")) c->oob_angle_deg = fv;
            else if (KEY("reengage_deg")) c->reengage_deg = fv;
            else if (KEY("reengage_rate")) c->reengage_rate = fv;
        }
        else if (ieq(section, "sbus"))
        {
            if (KEY("drive_channel")) c->sbus.drive_channel = (int)fv;
            else if (KEY("turn_channel")) c->sbus.turn_channel = (int)fv;
            else if (KEY("drive_scale")) c->sbus.drive_scale = fv;
            else if (KEY("turn_scale")) c->sbus.turn_scale = fv;
            else if (KEY("turn_rate")) c->sbus.turn_rate = fv;
            else if (KEY("drive_invert")) c->sbus.drive_invert = (int)fv;
            else if (KEY("turn_invert")) c->sbus.turn_invert = (int)fv;
            else if (KEY("deadband")) c->sbus.deadband = fv;
            else if (KEY("require_center")) c->sbus.require_center = (int)fv;
        }
        else if (ieq(section, "motor"))
        {
            if (KEY("mode")) c->motor.mode = (int)fv;
            else if (KEY("qpps_max")) c->motor.qpps_max = (int)fv;
            else if (KEY("accel_qpps")) c->motor.accel_qpps = (int)fv;
            else if (KEY("max_amps")) c->motor.max_amps = fv;
            else if (KEY("friction_ff")) c->motor.friction_ff = fv;
            else if (KEY("duty_ref_v")) c->motor.duty_ref_v = fv;
            else if (KEY("min_batt_v")) c->motor.min_batt_v = fv;
            else if (KEY("max_batt_v")) c->motor.max_batt_v = fv;
            else if (KEY("pol_l")) c->motor.pol_l = fv;
            else if (KEY("pol_r")) c->motor.pol_r = fv;
            else if (KEY("enc_pol_l")) c->motor.enc_pol_l = fv;
            else if (KEY("enc_pol_r")) c->motor.enc_pol_r = fv;
            else if (KEY("claw_kp")) c->motor.claw_kp = fv;
            else if (KEY("claw_ki")) c->motor.claw_ki = fv;
            else if (KEY("claw_kd")) c->motor.claw_kd = fv;
            else if (KEY("baud")) c->motor.baud = (int)fv;
        }
#undef KEY
    }

    fclose(f);
    LOG_INFO("robot_config: loaded %d keys from %s", n, path);
    return 0;
}

/* ── write ────────────────────────────────────────────────────────────────── */

int robot_config_save(const char *path, const robot_config_t *c)
{
    if (!path)
        path = ROBOT_CONFIG_DEFAULT;

    /* Write to a temp file and rename. A power cut mid-write leaves the old
     * config intact rather than a truncated one — this file is the only copy
     * of a calibration that takes bench time to reproduce. */
    char tmp[512];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);

    FILE *f = fopen(tmp, "w");
    if (!f)
    {
        LOG_ERROR("robot_config_save: cannot open %s: %s", tmp, strerror(errno));
        return -1;
    }

    fprintf(f, "# robot.conf — balance_bot configuration\n");
    fprintf(f, "#\n");
    fprintf(f, "# Written by the firmware whenever anything is tuned. Hand-editing is\n");
    fprintf(f, "# fine; restart balance_bot to apply. Sections and keys are\n");
    fprintf(f, "# case-insensitive, order does not matter, unknown keys are ignored.\n");
    fprintf(f, "\n");

    fprintf(f, "# Balance loop: pitch angle -> motor duty. A real PID.\n");
    fprintf(f, "[system]\n");
    fprintf(f, "arm_at_boot = %d\n", c->arm_at_boot);
    fprintf(f, "oob_angle_deg = %.1f\n", c->oob_angle_deg);
    fprintf(f, "# After a cut, motors return only inside reengage_deg AND below\n");
    fprintf(f, "# reengage_rate deg/s. 0 = re-engage at oob_angle_deg (old behaviour).\n");
    fprintf(f, "reengage_deg = %.1f\n", c->reengage_deg);
    fprintf(f, "reengage_rate = %.1f\n", c->reengage_rate);
    fprintf(f, "kick_assist = %d\n", c->kick_assist);
    fprintf(f, "kick_max_deg = %.1f\n", c->kick_max_deg);
    fprintf(f, "kick_duty = %.2f\n", c->kick_duty);
    fprintf(f, "kick_timeout_ms = %d\n", c->kick_timeout_ms);
    fprintf(f, "# Current limit during a kick, amps per motor. 0 = keep the claw's own.\n");
    fprintf(f, "kick_amps = %.2f\n", c->kick_amps);
    fprintf(f, "\n");
    fprintf(f, "# Two gain sets. [pitch]/[yaw] are live in velocity modes (1, 2);\n");
    fprintf(f, "# [pitch_duty]/[yaw_duty] in duty mode (0). The inactive set is kept as is.\n");
    fprintf(f, "[pitch]\n");
    fprintf(f, "kp = %.4f\n", c->pitch.kp);
    fprintf(f, "ki = %.4f\n", c->pitch.ki);
    fprintf(f, "kd = %.4f\n", c->pitch.kd);
    fprintf(f, "# d_src: 0 = difference the DMP angle, 1 = gyro rate (cleaner above 10 Hz)\n");
    fprintf(f, "d_src = %d\n", c->pitch_d_src);
    fprintf(f, "\n");
    fprintf(f, "[pitch_duty]\n");
    fprintf(f, "kp = %.4f\n", c->pitch_duty.kp);
    fprintf(f, "ki = %.4f\n", c->pitch_duty.ki);
    fprintf(f, "kd = %.4f\n", c->pitch_duty.kd);
    fprintf(f, "\n");

    fprintf(f, "# Steering loop: wheel-rotation difference -> differential duty. A real PID.\n");
    fprintf(f, "[yaw]\n");
    fprintf(f, "kp = %.4f\n", c->yaw.kp);
    fprintf(f, "ki = %.4f\n", c->yaw.ki);
    fprintf(f, "kd = %.4f\n", c->yaw.kd);
    fprintf(f, "gyro_scale = %.4f\n", c->yaw_gyro_scale);
    fprintf(f, "# Mixer cap on the yaw differential (duty). Balance always wins:\n");
    fprintf(f, "# the cap shrinks linearly from taper_start to 0 at |balance| = 1.\n");
    fprintf(f, "max_authority = %.3f\n", c->yaw_max_authority);
    fprintf(f, "# While a turn is commanded (stick, Pi, or a yaw nudge in the last 2 s)\n");
    fprintf(f, "# the cap is max_authority_turn, and turn_ff x stick is added directly.\n");
    fprintf(f, "max_authority_turn = %.3f\n", c->yaw_max_authority_turn);
    fprintf(f, "turn_ff = %.3f\n", c->yaw_turn_ff);
    fprintf(f, "\n");
    fprintf(f, "[yaw_duty]\n");
    fprintf(f, "kp = %.4f\n", c->yaw_duty.kp);
    fprintf(f, "ki = %.4f\n", c->yaw_duty.ki);
    fprintf(f, "kd = %.4f\n", c->yaw_duty.kd);
    fprintf(f, "taper_start = %.3f\n", c->yaw_taper_start);
    fprintf(f, "\n");

    fprintf(f, "# Position hold: encoder error -> lean-angle bias.\n");
    fprintf(f, "# NOT a PID — no gains. Zone-scheduled: |error| picks a zone, the\n");
    fprintf(f, "# correction is error/scale_N, then velocity-damped and clamped.\n");
    fprintf(f, "# scale_* are DIVISORS: larger means weaker correction.\n");
    fprintf(f, "[position]\n");
    fprintf(f, "zone_a            = %d\n", c->position.zone_a);
    fprintf(f, "zone_b            = %d\n", c->position.zone_b);
    fprintf(f, "zone_c            = %d\n", c->position.zone_c);
    fprintf(f, "scale_a           = %.3f\n", c->position.scale_a);
    fprintf(f, "scale_b           = %.3f\n", c->position.scale_b);
    fprintf(f, "scale_c           = %.3f\n", c->position.scale_c);
    fprintf(f, "scale_d           = %.3f\n", c->position.scale_d);
    fprintf(f, "vel_scale_stop    = %.3f\n", c->position.vel_scale_stop);
    fprintf(f, "vel_src           = %d\n", c->position.vel_src);
    fprintf(f, "vel_damp_fc       = %.3f\n", c->position.vel_damp_fc);
    fprintf(f, "vel_damp_max      = %.3f\n", c->position.vel_damp_max);
    fprintf(f, "pos_ki            = %.5f\n", c->position.pos_ki);
    fprintf(f, "pos_i_max         = %.3f\n", c->position.pos_i_max);
    fprintf(f, "vel_scale_move    = %.3f\n", c->position.vel_scale_move);
    fprintf(f, "vel_scale_turning = %.3f\n", c->position.vel_scale_turning);
    fprintf(f, "stopped_vel       = %d\n", c->position.stopped_vel);
    fprintf(f, "hold_after_oob_ms = %d\n", c->position.hold_after_oob_ms);
    fprintf(f, "# Push yield: velDamp saturated for yield_ms -> give up the spot, keep\n");
    fprintf(f, "# yield_damp_gain of the damping, ramp back in once stopped. 0 = off.\n");
    fprintf(f, "yield_ms          = %d\n", c->position.yield_ms);
    fprintf(f, "yield_damp_gain   = %.3f\n", c->position.yield_damp_gain);
    fprintf(f, "yield_err_ticks   = %d\n", c->position.yield_err_ticks);
    fprintf(f, "pos_deadband      = %d\n", c->position.pos_deadband);
    fprintf(f, "max_correction    = %.3f\n", c->position.max_correction);
    fprintf(f, "max_angle_rate    = %.3f\n", c->position.max_angle_rate);
    fprintf(f, "back_to_spot      = %d\n", c->position.back_to_spot);
    fprintf(f, "drive_mode        = %d\n", c->position.drive_mode);
    fprintf(f, "drive_rate        = %.1f\n", c->position.drive_rate);
    fprintf(f, "runaway_limit     = %d\n", c->position.runaway_limit);
    fprintf(f, "lead_max          = %d\n", c->position.lead_max);
    fprintf(f, "# lead cap while a drive command is applied (ticks); 0 = lead_max\n");
    fprintf(f, "drive_lead_max    = %d\n", c->position.drive_lead_max);
    fprintf(f, "return_rate       = %.1f\n", c->position.return_rate);
    fprintf(f, "return_accel      = %.1f\n", c->position.return_accel);
    fprintf(f, "\n");

    fprintf(f, "# IMU mounting calibration. pitch_offset is the RAW pitch angle at\n");
    fprintf(f, "# which the robot actually balances — set by zero_imu, then trimmed.\n");
    fprintf(f, "# theta (deg) = pitch_offset - raw_pitch_deg\n");
    fprintf(f, "# Getting this wrong by a degree makes the bot creep and eats a fifth\n");
    fprintf(f, "# of the position hold's correction authority standing still.\n");
    fprintf(f, "[imu]\n");
    fprintf(f, "pitch_offset     = %.4f\n", c->imu.pitch_offset);
    fprintf(f, "yaw_offset       = %.4f\n", c->imu.yaw_offset);
    fprintf(f, "pitch_dot_offset = %.4f\n", c->imu.pitch_dot_offset);
    fprintf(f, "pitch_axis       = %d\n", c->imu.pitch_axis);
    fprintf(f, "theta_trim       = %.4f\n", c->theta_trim);
    fprintf(f, "\n");

    fprintf(f, "# Transmitter mapping. Channel numbers are 1-based, as shown on the TX.\n");
    fprintf(f, "#   drive_channel  CH2 (Ele) springs back to centre; CH3 (Thr) stays put.\n");
    fprintf(f, "#   drive_scale    multiplies the stick. MAX_THETA_REF is 17 deg, so 1.0\n");
    fprintf(f, "#                  asks for a 17 deg lean at full stick and will throw\n");
    fprintf(f, "#                  the bot over. Start low.\n");
    fprintf(f, "#   require_center drive stays 0 until the stick has been seen near\n");
    fprintf(f, "#                  centre. Matters for a ratcheted throttle, which rests\n");
    fprintf(f, "#                  at the bottom and would otherwise read as full reverse.\n");
    fprintf(f, "[sbus]\n");
    fprintf(f, "drive_channel  = %d\n", c->sbus.drive_channel);
    fprintf(f, "turn_channel   = %d\n", c->sbus.turn_channel);
    fprintf(f, "drive_scale    = %.3f\n", c->sbus.drive_scale);
    fprintf(f, "turn_scale     = %.3f\n", c->sbus.turn_scale);
    fprintf(f, "turn_rate      = %.1f\n", c->sbus.turn_rate);
    fprintf(f, "drive_invert   = %d\n", c->sbus.drive_invert);
    fprintf(f, "turn_invert    = %d\n", c->sbus.turn_invert);
    fprintf(f, "deadband       = %.3f\n", c->sbus.deadband);
    fprintf(f, "require_center = %d\n", c->sbus.require_center);
    fprintf(f, "\n");

    fprintf(f, "# RoboClaw drive stage. mode: 0=duty 1=velocity 2=velocity+accel\n");
    fprintf(f, "[motor]\n");
    fprintf(f, "mode       = %d\n", c->motor.mode);
    fprintf(f, "qpps_max   = %d\n", c->motor.qpps_max);
    fprintf(f, "accel_qpps = %d\n", c->motor.accel_qpps);
    fprintf(f, "max_amps   = %.2f\n", c->motor.max_amps);
    fprintf(f, "# Duty mode only: duty added in the command direction to beat stiction. 0 = off\n");
    fprintf(f, "friction_ff = %.3f\n", c->motor.friction_ff);
    fprintf(f, "# Duty mode only: volts the duty gains were tuned at; duty is scaled by\n");
    fprintf(f, "# duty_ref_v / battery volts so torque per duty holds as the pack sags. 0 = off\n");
    fprintf(f, "duty_ref_v = %.1f\n", c->motor.duty_ref_v);
    fprintf(f, "# RoboClaw main battery limits, volts; 0 = leave the claw's own\n");
    fprintf(f, "min_batt_v = %.1f\n", c->motor.min_batt_v);
    fprintf(f, "max_batt_v = %.1f\n", c->motor.max_batt_v);
    fprintf(f, "pol_l      = %.1f\n", c->motor.pol_l);
    fprintf(f, "pol_r      = %.1f\n", c->motor.pol_r);
    fprintf(f, "enc_pol_l  = %.1f\n", c->motor.enc_pol_l);
    fprintf(f, "enc_pol_r  = %.1f\n", c->motor.enc_pol_r);
    fprintf(f, "baud       = %d\n", c->motor.baud);
    fprintf(f, "# RoboClaw internal velocity PID — only used in modes 1 and 2.\n");
    fprintf(f, "claw_kp    = %.4f\n", c->motor.claw_kp);
    fprintf(f, "claw_ki    = %.4f\n", c->motor.claw_ki);
    fprintf(f, "claw_kd    = %.4f\n", c->motor.claw_kd);

    fflush(f);
    fsync(fileno(f));
    fclose(f);

    if (rename(tmp, path) != 0)
    {
        LOG_ERROR("robot_config_save: rename %s -> %s failed: %s",
                  tmp, path, strerror(errno));
        return -1;
    }
    LOG_INFO("robot_config: saved %s", path);
    return 0;
}

/* ── live globals <-> struct ──────────────────────────────────────────────── */

void robot_config_get_current(robot_config_t *c)
{
    robot_config_defaults(c);
    robot_gains_store_live(); /* live PIDs -> the set for the current mode */
    c->pitch = g_gains_pitch_vel;
    c->yaw = g_gains_yaw_vel;
    c->pitch_duty = g_gains_pitch_duty;
    c->yaw_duty = g_gains_yaw_duty;
    c->yaw_gyro_scale = g_yaw_gyro_scale;
    c->yaw_max_authority = g_yaw_max_authority;
    c->yaw_max_authority_turn = g_yaw_max_authority_turn;
    c->yaw_turn_ff = g_yaw_turn_ff;
    c->yaw_taper_start = g_yaw_taper_start;
    c->pitch_d_src = g_pitch_d_src;
    c->kick_assist = g_kick_assist;
    c->kick_max_deg = g_kick_max_deg;
    c->kick_duty = g_kick_duty;
    c->kick_amps = g_kick_amps;
    c->kick_timeout_ms = g_kick_timeout_ms;
    c->position = g_pos_config;
    c->motor = g_motor_config;
    c->imu = g_imu_offsets;
    c->sbus = g_sbus_config;
    c->theta_trim = state.theta_offset;
    c->arm_at_boot = g_arm_at_boot;
    c->oob_angle_deg = g_oob_angle_deg;
    c->reengage_deg = g_reengage_deg;
    c->reengage_rate = g_reengage_rate;
}

void robot_config_apply(const robot_config_t *c)
{
    g_gains_pitch_vel = c->pitch;
    g_gains_yaw_vel = c->yaw;
    g_gains_pitch_duty = c->pitch_duty;
    g_gains_yaw_duty = c->yaw_duty;
    robot_gains_select(c->motor.mode);
    g_yaw_gyro_scale = c->yaw_gyro_scale;
    g_yaw_max_authority = c->yaw_max_authority;
    g_yaw_max_authority_turn = c->yaw_max_authority_turn;
    g_yaw_turn_ff = c->yaw_turn_ff;
    g_yaw_taper_start = c->yaw_taper_start;
    g_pitch_d_src = c->pitch_d_src;
    g_kick_assist = c->kick_assist;
    g_kick_max_deg = c->kick_max_deg;
    g_kick_duty = c->kick_duty;
    g_kick_amps = c->kick_amps;
    g_kick_timeout_ms = c->kick_timeout_ms;
    g_pos_config = c->position;
    g_motor_config = c->motor;
    g_imu_offsets = c->imu;
    g_sbus_config = c->sbus;
    state.theta_offset = c->theta_trim;
    g_arm_at_boot = c->arm_at_boot;
    g_oob_angle_deg = c->oob_angle_deg;
    g_reengage_deg = c->reengage_deg;
    g_reengage_rate = c->reengage_rate;
}

const char *robot_config_default_path(void)
{
    return ROBOT_CONFIG_DEFAULT;
}

int robot_config_save_current(const char *path)
{
    robot_config_t c;
    robot_config_get_current(&c);
    return robot_config_save(path, &c);
}


/* ── the two apply helpers that outlived pid_config.c ─────────────────────── */

void pos_config_apply(const pos_config_t *cfg)
{
    g_pos_config = *cfg;
    LOG_INFO("pos_config applied: zones=%d/%d/%d scales=%.0f/%.0f/%.0f/%.0f "
             "vel=%.0f/%.0f/%.0f stopped=%d maxcorr=%.1f rate=%.1f bts=%d",
             cfg->zone_a, cfg->zone_b, cfg->zone_c,
             cfg->scale_a, cfg->scale_b, cfg->scale_c, cfg->scale_d,
             cfg->vel_scale_stop, cfg->vel_scale_move, cfg->vel_scale_turning,
             cfg->stopped_vel, cfg->max_correction,
             cfg->max_angle_rate, cfg->back_to_spot);
}

void motor_config_apply(const motor_config_t *cfg)
{
    /* A mode change swaps the live gain set. Store what the live PIDs hold
     * into the OLD mode's set first, so dashboard edits are not lost. */
    const int old_mode = g_motor_config.mode;
    robot_gains_store_live();
    g_motor_config = *cfg;
    if (cfg->mode != old_mode)
    {
        robot_gains_select(cfg->mode);
        LOG_WARN("motor mode %d -> %d: live gains switched to the %s set",
                 old_mode, cfg->mode, cfg->mode == MOTOR_HAL_MODE_DUTY ? "duty" : "velocity");
    }
    LOG_INFO("motor_config applied: mode=%d qpps_max=%d accel_qpps=%d pol_l=%.1f pol_r=%.1f "
             "enc_pol_l=%.1f enc_pol_r=%.1f claw_kp=%.4f claw_ki=%.4f claw_kd=%.4f max_amps=%.2f",
             cfg->mode, cfg->qpps_max, cfg->accel_qpps, cfg->pol_l, cfg->pol_r,
             cfg->enc_pol_l, cfg->enc_pol_r, cfg->claw_kp, cfg->claw_ki, cfg->claw_kd,
             cfg->max_amps);
    /* Config changes reach the controller here, not just this struct. */
    if (cfg->max_amps > 0.0f)
        motor_hal_set_current_limit(cfg->max_amps);
    motor_hal_set_batt_limits(cfg->min_batt_v, cfg->max_batt_v);
}

/* ── migration ────────────────────────────────────────────────────────────── */

/**
 * Read the old positional pidconfig.txt. Layout, which existed only in comments:
 *   line 1: legacy holdPosition flag, unused
 *   line 2: balance_angle / theta trim
 *   line 3: balance  kp ki kd
 *   line 4: steering kp ki kd
 *   then "# pos_config" and "# motor_config" key=value sections
 */
static int load_legacy_pid(const char *path, robot_config_t *c)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;

    int dummy;
    if (fscanf(f, "%d", &dummy) != 1) { fclose(f); return -1; }
    if (fscanf(f, "%f", &c->theta_trim) != 1) { fclose(f); return -1; }
    if (fscanf(f, "%f %f %f", &c->pitch.kp, &c->pitch.ki, &c->pitch.kd) != 3)
    { fclose(f); return -1; }
    if (fscanf(f, "%f %f %f", &c->yaw.kp, &c->yaw.ki, &c->yaw.kd) != 3)
    { fclose(f); return -1; }

    /* The trailing key=value sections are section-agnostic in the old format —
     * keys are unique across pos_config and motor_config, so a flat sweep is
     * safe and avoids depending on the "# pos_config" marker being present. */
    char line[256];
    while (fgets(line, sizeof(line), f))
    {
        char *s = trim(line);
        if (!*s || *s == '#')
            continue;
        char *eq = strchr(s, '=');
        if (!eq)
            continue;
        *eq = '\0';
        char *k = trim(s);
        float v = strtof(trim(eq + 1), NULL);
        if (ieq(k, "zone_a")) c->position.zone_a = (int32_t)v;
        else if (ieq(k, "zone_b")) c->position.zone_b = (int32_t)v;
        else if (ieq(k, "zone_c")) c->position.zone_c = (int32_t)v;
        else if (ieq(k, "scale_a")) c->position.scale_a = v;
        else if (ieq(k, "scale_b")) c->position.scale_b = v;
        else if (ieq(k, "scale_c")) c->position.scale_c = v;
        else if (ieq(k, "scale_d")) c->position.scale_d = v;
        else if (ieq(k, "vel_scale_stop")) c->position.vel_scale_stop = v;
        else if (ieq(k, "vel_src")) c->position.vel_src = (int32_t)v;
        else if (ieq(k, "vel_damp_fc")) c->position.vel_damp_fc = v;
        else if (ieq(k, "vel_damp_max")) c->position.vel_damp_max = v;
        else if (ieq(k, "pos_ki")) c->position.pos_ki = v;
        else if (ieq(k, "pos_i_max")) c->position.pos_i_max = v;
        else if (ieq(k, "vel_scale_move")) c->position.vel_scale_move = v;
        else if (ieq(k, "vel_scale_turning")) c->position.vel_scale_turning = v;
        else if (ieq(k, "stopped_vel")) c->position.stopped_vel = (int32_t)v;
        else if (ieq(k, "max_correction")) c->position.max_correction = v;
        else if (ieq(k, "max_angle_rate")) c->position.max_angle_rate = v;
        else if (ieq(k, "back_to_spot")) c->position.back_to_spot = (int)v;
        else if (ieq(k, "drive_mode")) c->position.drive_mode = (int)v;
        else if (ieq(k, "drive_rate")) c->position.drive_rate = v;
        else if (ieq(k, "runaway_limit")) c->position.runaway_limit = (int32_t)v;
        else if (ieq(k, "lead_max")) c->position.lead_max = (int32_t)v;
        else if (ieq(k, "drive_lead_max")) c->position.drive_lead_max = (int32_t)v;
        else if (ieq(k, "return_rate")) c->position.return_rate = v;
        else if (ieq(k, "return_accel")) c->position.return_accel = v;
        else if (ieq(k, "pos_deadband")) c->position.pos_deadband = (int32_t)v;
        else if (ieq(k, "mode")) c->motor.mode = (int)v;
        else if (ieq(k, "qpps_max")) c->motor.qpps_max = (int)v;
        else if (ieq(k, "accel_qpps")) c->motor.accel_qpps = (int)v;
        else if (ieq(k, "max_amps")) c->motor.max_amps = v;
        else if (ieq(k, "min_batt_v")) c->motor.min_batt_v = v;
        else if (ieq(k, "max_batt_v")) c->motor.max_batt_v = v;
        else if (ieq(k, "pol_l")) c->motor.pol_l = v;
        else if (ieq(k, "pol_r")) c->motor.pol_r = v;
        else if (ieq(k, "enc_pol_l")) c->motor.enc_pol_l = v;
        else if (ieq(k, "enc_pol_r")) c->motor.enc_pol_r = v;
        else if (ieq(k, "claw_kp")) c->motor.claw_kp = v;
        else if (ieq(k, "claw_ki")) c->motor.claw_ki = v;
        else if (ieq(k, "claw_kd")) c->motor.claw_kd = v;
        else if (ieq(k, "baud")) c->motor.baud = (int)v;
    }
    fclose(f);
    return 0;
}

/** Old IMU file: bare "key value" pairs, space separated, no sections. */
static int load_legacy_imu(const char *path, robot_config_t *c)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    char k[64];
    float v;
    int n = 0;
    while (fscanf(f, "%63s %f", k, &v) == 2)
    {
        if (ieq(k, "pitch_offset")) { c->imu.pitch_offset = v; n++; }
        else if (ieq(k, "yaw_offset")) { c->imu.yaw_offset = v; n++; }
        else if (ieq(k, "yaw_gyro_scale")) { c->yaw_gyro_scale = v; n++; }
        else if (ieq(k, "pitch_dot_offset")) { c->imu.pitch_dot_offset = v; n++; }
        else if (ieq(k, "pitch_axis")) { c->imu.pitch_axis = (int)v; n++; }
    }
    fclose(f);
    return n > 0 ? 0 : -1;
}

int robot_config_load_or_migrate(const char *path, robot_config_t *c)
{
    if (!path)
        path = ROBOT_CONFIG_DEFAULT;

    robot_config_defaults(c);

    if (robot_config_load(path, c) == 0)
        return 0;

    /* No robot.conf. Pull whatever the old files hold and write the new one.
     * Losing pitch_offset here means an hour on the bench, so this is loud
     * about what it found and what it did not. */
    LOG_WARN("robot_config: %s not found — migrating from legacy files", path);

    int got_pid = (load_legacy_pid(LEGACY_PID_FILE, c) == 0);
    LOG_WARN("  %s: %s", LEGACY_PID_FILE, got_pid ? "migrated" : "absent/unreadable");

    int got_imu = (load_legacy_imu(LEGACY_IMU_FILE, c) == 0);
    if (!got_imu)
        got_imu = (load_legacy_imu(LEGACY_IMU_FILE_BACKUP, c) == 0);
    LOG_WARN("  IMU offsets: %s (pitch_offset=%.4f)",
             got_imu ? "migrated" : "NOT FOUND — recalibrate with zero_imu",
             c->imu.pitch_offset);

    if (!got_pid && !got_imu)
    {
        LOG_WARN("robot_config: nothing to migrate, using compile-time defaults");
    }

    if (robot_config_save(path, c) == 0)
    {
        char cwd[512];
        LOG_WARN("robot_config: wrote %s (cwd %s) — the legacy files are now unused",
                 path, getcwd(cwd, sizeof cwd) ? cwd : "?");
    }
    else
    {
        /* Silence here was a trap: the migration would report success, the robot
         * would fly on values held only in memory, and the next restart would
         * migrate from scratch again. If the path is relative it resolves against
         * the service's WorkingDirectory, which is a common reason this fails. */
        char cwd[512];
        LOG_ERROR("robot_config: FAILED to write %s (cwd %s): %s — "
                  "config is in memory only and will NOT survive a restart",
                  path, getcwd(cwd, sizeof cwd) ? cwd : "?", strerror(errno));
    }

    return 0;
}
