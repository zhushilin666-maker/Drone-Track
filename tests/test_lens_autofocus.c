#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vision_track.h"
#include "sensors.h"
#include "lens_autofocus.h"

static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
static sensors_range_sample_t mock_range;
int sensors_range_get(sensors_range_sample_t *s) { *s = mock_range; return s->valid; }
static vision_track_state_t mock_vision;
const vision_track_state_t *vision_track_state(void) { return &mock_vision; }

#include "lens_autofocus_under_test.c"

/* Simulated physical lens positions: phys_pos[m] <= 0 pulls optical switch LOW (0V). */
static int32_t phys_pos[2], last_move[2];
static unsigned int move_calls[2];
static uint8_t sim_busy;
static uint8_t sim_lim_mask(void)
{
    return (uint8_t)((phys_pos[0] <= 0 ? 1U : 0U) | (phys_pos[1] <= 0 ? 2U : 0U));
}
static int sim_move(unsigned int motor, int32_t steps)
{
    assert(motor < 2U && steps != 0 && steps >= -4096 && steps <= 4096);
    last_move[motor] = steps;
    ++move_calls[motor];
    sim_busy |= (uint8_t)(1U << motor);
    return 1;
}
static void sim_complete(unsigned int motor)
{
    if (sim_busy & (1U << motor)) {
        int32_t d = (cal.home_dir[motor] < 0) ? last_move[motor] : -last_move[motor];
        phys_pos[motor] += d;
        lens_af_on_steps(motor, last_move[motor]);
        sim_busy &= (uint8_t)~(1U << motor);
    }
}
static void run_homing_to_finish(unsigned int max_iters)
{
    unsigned int k;
    for (k = 0; k < max_iters && lens_af_is_homing(); ++k) {
        tick += 17U;
        lens_af_poll(tick, 1, sim_busy, sim_lim_mask(), 0, 0, sim_move);
        sim_complete(0);
        sim_complete(1);
    }
    tick += 17U;
    lens_af_poll(tick, 1, sim_busy, sim_lim_mask(), 0, 0, sim_move);
}

int main(void)
{
    /* 1. Brand-new MCU boot loads compiled-in 15x2 production calibration directly from code (no Flash). */
    lens_af_init();
    assert(!lens_af_is_homed() && lens_af_is_enabled());
    assert(lens_af_zoom_mag_permille() == 1000U); /* unhomed returns 1.00x */
    assert(cal.max_steps[0] == 5200U && cal.max_steps[1] == 2150U);
    assert(cal.home_dir[0] == -1 && cal.home_dir[1] == -1);
    assert(cal.az_tele_dir == -1 && cal.az_mode == AZ_MODE_AUTO && cal.az_target_permille == 120U);
    assert(cal.backlash[0] == 0U && cal.backlash[1] == 0U);
    assert(cal.n_zoom == 15U && cal.n_dist == 3U && cal.auto_home == 1U);
    assert(cal.dist_dm[0] == 21U && cal.dist_dm[1] == 125U && cal.dist_dm[2] == 2800U && cal.iris_tele_offset == 0);
    assert(lens_af_lookup(0, 21) == 895 && lens_af_lookup(0, 125) == 515 && lens_af_lookup(0, 2800) == 407);
    assert(cal.zoom_steps[14] == 5200U);
    assert(lens_af_lookup(5200, 21) == 700 && lens_af_lookup(5200, 125) == 696 && lens_af_lookup(5200, 2800) == 695);
    /* Gaussian rational 1/R optical model across 2.1m..280m (eliminating ~30-step breathing chord error near 4m)
     * + safe near extrapolation down to 1.5m (15 dm). */
    {
        int32_t f_6m = lens_af_lookup(0, 60);
        int32_t f_40dm = lens_af_lookup(0, 40);
        int32_t f_38dm = lens_af_lookup(0, 38);
        int32_t f_37dm = lens_af_lookup(0, 37);
        int32_t f_21dm = lens_af_lookup(0, 21);
        int32_t f_15dm = lens_af_lookup(0, 15);
        int32_t f_5dm = lens_af_lookup(0, 5); /* clamped at 15 dm */
        assert(f_6m > 407 && f_40dm > f_6m && f_37dm > f_40dm && f_21dm > f_37dm);
        assert(abs(f_37dm - 722) <= 5 && abs(f_38dm - 722) <= 3); /* matches bench ~4m sharp focus (722 steps) */
        assert(f_15dm > f_21dm && f_5dm == f_15dm && f_15dm < 1400);
        assert(lens_af_lookup(5000, 15) == 754); /* anti-reversal guard holds flat wide-end row */
    }

    /* 2. Boot initialization: optical homing (0,0) -> automatic pull to full wide-angle (5200),
     * completely immune to external stop signals until reaching wide-angle! */
    lens_af_set_iris(1U, 600U); /* boot enables IRIS 600 */
    assert(lens_af_is_initializing() && !lens_af_wants_range());
    phys_pos[0] = 80; phys_pos[1] = 60; sim_busy = 0;
    lens_af_poll(tick += 20U, 1, 0, sim_lim_mask(), 1U, 0, sim_move); /* starts even if inhibit==1 */
    assert(lens_af_is_homing() && lens_af_is_initializing() && !lens_af_wants_range());
    lens_af_on_stop(); /* external stop during boot init MUST be ignored! */
    assert(lens_af_is_homing() && lens_af_is_initializing());
    run_homing_to_finish(200);
    /* Homed at (0,0), now automatically in BOOT_GOTO_WIDE pulling to (5200, 695). */
    assert(lens_af_is_homed() && lens_af_is_initializing() && !lens_af_wants_range());
    lens_af_on_stop(); /* still ignored during pull-to-wide! */
    for (unsigned int k = 0; k < 20U && lens_af_is_initializing(); ++k) {
        tick += 20U;
        lens_af_poll(tick, 1, sim_busy, sim_lim_mask(), 1U, 0, sim_move);
        sim_complete(0);
        sim_complete(1);
    }
    assert(!lens_af_is_initializing() && !lens_af_init_failed() && lens_af_wants_range());
    assert(lens_af_pos(0) == 5200 && lens_af_pos(1) == lens_af_lookup(5200, 2800)); /* native IRIS 600 wide-angle focus! */
    assert(lens_af_zoom_mag_permille() == 1000U); /* Wide endpoint. */
    lens_af_set_iris(0U, 600U); /* test baseline table below before Section 7 re-tests iris */

    /* 3. Anti-background-penetration guard + sky-timeout smooth decay back to far column. */
    mock_range.enabled = 1; mock_range.valid = 1; mock_range.seq = 1; mock_range.distance_dm = 125;
    tick += 50U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
    if (sim_busy & 2U) sim_complete(1);
    assert(range_filtered_dm == 125U);

    /* 3 transient background-penetration frames (2800 dm) must NOT yank focus away from 125 dm! */
    for (unsigned int k = 0; k < 3U; ++k) {
        ++mock_range.seq; mock_range.distance_dm = 2800U;
        tick += 40U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(range_filtered_dm == 125U);

    /* Return to drone echo resets far_confirm; then 5 consecutive far echoes DO confirm real pan! */
    ++mock_range.seq; mock_range.distance_dm = 128U;
    tick += 40U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
    if (sim_busy & 2U) sim_complete(1);
    assert(range_filtered_dm <= 128U);

    for (unsigned int k = 0; k < 5U; ++k) {
        ++mock_range.seq; mock_range.distance_dm = 2500U;
        tick += 40U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(range_filtered_dm == 2500U);

    /* Re-acquire near 125 dm. */
    for (unsigned int k = 0; k < 4U; ++k) {
        ++mock_range.seq; mock_range.distance_dm = 125U;
        tick += 40U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(range_filtered_dm < 500U);

    /* Sensor powered OFF (enabled=0) must freeze focus indefinitely, never decaying to infinity! */
    mock_range.enabled = 0; mock_range.valid = 0;
    uint16_t held_dm = range_filtered_dm;
    for (unsigned int k = 0; k < 20U; ++k) {
        tick += 250U;
        lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(range_filtered_dm == held_dm);

    /* Sensor ON (enabled=1) aiming at empty sky (valid=0): holds for 1.5s, then decays to 0 (far). */
    mock_range.enabled = 1; mock_range.valid = 0;
    tick += 1200U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
    if (sim_busy & 2U) sim_complete(1);
    assert(range_filtered_dm == held_dm);

    for (unsigned int k = 0; k < 30U; ++k) {
        tick += 60U;
        lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(range_filtered_dm == 0U);

    /* 4. Manual focus override pauses AF for 2 seconds. */
    unsigned int before = move_calls[1];
    lens_af_on_steps(0, -400);
    lens_af_on_manual_focus(tick);
    tick += 1000U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
    assert(move_calls[1] == before);
    tick += 1050U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
    assert(move_calls[1] == before + 1U);
    sim_complete(1);

    /* 5. Zero-backlash default exact positioning + configurable LENS BACKLASH & upper soft-limit clamp. */
    assert(lens_af_console("LENS ZERO", 1, 1, 0, 0, sim_move));
    lens_af_on_steps(0, 1400);
    lens_af_on_steps(1, 1672);
    assert(effective_pos(0) == 1400 && effective_pos(1) == 1672);
    lens_af_on_steps(0, 560); /* pos[0]=1960, past apex -> M2 reverses cleanly without fake overshoot */
    {
        int32_t expected_target = lens_af_lookup(1960, 2800);
        for (int k = 0; k < 10; ++k) {
            tick += 30U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
            if (sim_busy & 2U) sim_complete(1);
        }
        assert(abs(pos[1] - expected_target) < (int)cal.af_deadband);
    }
    assert(lens_af_console("LENS BACKLASH 15 36", 1, 1, 0, 0, sim_move));
    assert(cal.backlash[0] == 15U && cal.backlash[1] == 36U);
    assert(lens_af_console("LENS BACKLASH 0 0", 1, 1, 0, 0, sim_move));
    assert(cal.backlash[0] == 0U && cal.backlash[1] == 0U);
    lens_af_on_steps(0, 3230); /* pos[0]=5190 */
    assert(lens_af_clamp_move(0, 24) == 10);
    lens_af_on_steps(0, 10);   /* pos[0]=5200 (wide travel limit) */
    assert(lens_af_zoom_mag_permille() == 1000U);
    assert(lens_af_clamp_move(0, 24) == 0);
    assert(lens_af_clamp_move(0, -24) == -24);

    /* 5b. Continuous manual joystick zoom sweep 5200 -> 0 -> 5200 at 4.1m (41 dm):
     * VD-synchronized look-ahead + slope-capped zoom keeps instantaneous focus error <= 2 steps on EVERY frame! */
    {
        mock_range.enabled = 1; mock_range.valid = 1; mock_range.distance_dm = 41U;
        for (int k = 0; k < 4; ++k) { ++mock_range.seq; tick += 30U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move); sim_complete(1); }
        pos[0] = 5200; pos[1] = lens_af_lookup(5200, 41U);
        for (int iter = 0; iter < 600 && pos[0] > 0; ++iter) {
            int32_t z_step = lens_af_clamp_move(0, lens_af_limit_zoom_step(-24, 16U));
            if (pos[0] + z_step < 0) z_step = -pos[0];
            assert(z_step < 0 && z_step >= -16);
            sim_move(0, z_step);
            lens_af_set_zoom_inflight(z_step);
            tick += 33U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
            assert(last_move[1] >= -16 && last_move[1] <= 16);
            sim_complete(0);
            sim_complete(1);
            assert(abs(pos[1] - lens_af_lookup(pos[0], 41U)) <= 2);
        }
        assert(pos[0] == 0);
        for (int iter = 0; iter < 600 && pos[0] < 5200; ++iter) {
            int32_t z_step = lens_af_clamp_move(0, lens_af_limit_zoom_step(24, 16U));
            assert(z_step > 0 && z_step <= 16);
            sim_move(0, z_step);
            lens_af_set_zoom_inflight(z_step);
            tick += 33U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
            assert(last_move[1] >= -16 && last_move[1] <= 16);
            sim_complete(0);
            sim_complete(1);
            assert(abs(pos[1] - lens_af_lookup(pos[0], 41U)) <= 2);
        }
        assert(pos[0] == 5200);
        /* Restore far-column range state for Section 6. */
        mock_range.enabled = 1; mock_range.valid = 0;
        for (int k = 0; k < 40; ++k) { tick += 60U; lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move); sim_complete(1); }
        assert(range_filtered_dm == 0U);
    }

    /* 6. Target-Size Auto-Zoom (M1) + simultaneous 2D Autofocus (M2) + Centering Gate + Lost Fallback. */
    {
        /* Start at z=3000 (mid-wide). Off-center small target (cx=800000) MUST NOT zoom in! */
        assert(lens_af_console("LENS ZERO", 1, 1, 0, 0, sim_move));
        lens_af_on_steps(0, 3000);
        lens_af_on_steps(1, lens_af_lookup(3000, 2800));
        mock_vision.have_seq = 1; mock_vision.valid = 1; mock_vision.seq = 1; mock_vision.track_id = 7;
        mock_vision.cx = 800000; mock_vision.cy = 500000; /* off-center > 18% */
        mock_vision.width = 40000; mock_vision.height = 30000; /* 4% < 9.6% */
        before = move_calls[0];
        for (unsigned int k = 0; k < 5U; ++k) {
            ++mock_vision.seq; tick += 40U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK, sim_move);
            sim_complete(0); sim_complete(1);
        }
        assert(move_calls[0] == before && pos[0] == 3000); /* centering gate prevented zoom-in脱锁! */

        /* Once gimbal centers target (cx=500000, cy=500000), Auto-Zoom zooms IN (pos[0] decreases toward 0),
         * while M2 simultaneously maintains sharp focus within <= 2 steps on every frame! */
        mock_vision.cx = 500000; mock_vision.cy = 500000;
        for (unsigned int k = 0; k < 40U; ++k) {
            ++mock_vision.seq; tick += 40U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK, sim_move);
            sim_complete(0); sim_complete(1);
            assert(abs(effective_pos(1) - lens_af_lookup(effective_pos(0), 2800)) <= 2);
        }
        assert(pos[0] < 2500); /* zoomed IN toward telephoto (0) */

        /* Inside deadband (12% target -> 11.5% box), zoom holds dead-still with zero hunting! */
        mock_vision.track_id = 8; /* fresh track resets size filter immediately */
        mock_vision.width = 115000; mock_vision.height = 90000;
        int32_t held_zoom = pos[0];
        for (unsigned int k = 0; k < 10U; ++k) {
            ++mock_vision.seq; tick += 40U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK, sim_move);
            sim_complete(0); sim_complete(1);
        }
        assert(pos[0] == held_zoom);

        /* Huge target (30% box) EVEN off-center immediately zooms OUT (pos[0] increases toward 5200)! */
        mock_vision.track_id = 9;
        mock_vision.cx = 820000; mock_vision.width = 300000; mock_vision.height = 250000;
        for (unsigned int k = 0; k < 25U; ++k) {
            ++mock_vision.seq; tick += 40U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK, sim_move);
            sim_complete(0); sim_complete(1);
        }
        assert(pos[0] > held_zoom + 300);

        /* Manual zoom joystick pauses Auto-Zoom for 2.5 s while keeping M2 AF alive! */
        held_zoom = pos[0];
        lens_af_on_manual_zoom(tick);
        for (unsigned int k = 0; k < 10U; ++k) {
            ++mock_vision.seq; tick += 200U; /* 2.0s elapsed < 2.5s */
            lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK, sim_move);
            sim_complete(0); sim_complete(1);
        }
        assert(pos[0] == held_zoom);
        tick += 600U; ++mock_vision.seq; /* > 2.5s -> resumes */
        lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK, sim_move);
        sim_complete(0); sim_complete(1);
        assert(pos[0] > held_zoom);

        /* Target lost: holds zoom for 1.5s, then retreats smoothly toward wide-angle (5200) to re-acquire! */
        mock_vision.valid = 0;
        held_zoom = pos[0];
        tick += 1200U;
        lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK | LENS_AZ_GATE_SEARCH, sim_move);
        sim_complete(0); sim_complete(1);
        assert(pos[0] == held_zoom); /* held during brief occlusion */
        tick += 400U;
        for (unsigned int k = 0; k < 25U; ++k) {
            tick += 40U;
            lens_af_poll(tick, 1, sim_busy, 0, 0, LENS_AZ_GATE_TRACK | LENS_AZ_GATE_SEARCH, sim_move);
            sim_complete(0); sim_complete(1);
        }
        assert(pos[0] > held_zoom + 300);
        mock_vision.have_seq = 0;
    }

    /* 7. Iris focus-shift compensation (native IRIS 600 default = 0; configurable via LENS IRISOFF). */
    assert(lens_af_console("LENS ZERO", 1, 1, 0, 0, sim_move));
    lens_af_on_steps(0, 15); /* eff_z = 15 (~z=0, play=15) */
    lens_af_set_iris(1U, 600U);
    assert(iris_focus_offset() == 0); /* natively calibrated at IRIS 600 -> zero offset */
    assert(lens_af_console("LENS IRISOFF 30", 1, 1, 0, 0, sim_move) && cal.iris_tele_offset == 30);
    lens_af_set_iris(0U, 600U);
    assert(iris_focus_offset() == 0);
    lens_af_set_iris(1U, 600U);
    assert(iris_focus_offset() == 30); /* matches measured B1-A1 = 654-624 = +30! */
    lens_af_on_steps(0, 1385); /* pos[0]=1400, play=15 -> eff_z=1400 */
    assert(iris_focus_offset() == 20); /* matches measured B2-A2 = 1705-1685 = +20! */
    lens_af_on_steps(1, 1672);
    for (int k = 0; k < 6; ++k) {
        tick += 30U;
        lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(abs(effective_pos(1) - (1672 + 20)) < (int)cal.af_deadband);
    lens_af_set_iris(0U, 600U);
    for (int k = 0; k < 6; ++k) {
        tick += 30U;
        lens_af_poll(tick, 1, sim_busy, 0, 0, 0, sim_move);
        if (sim_busy & 2U) sim_complete(1);
    }
    assert(abs(effective_pos(1) - 1672) < (int)cal.af_deadband);
    assert(lens_af_console("LENS IRISOFF 0", 1, 1, 0, 0, sim_move) && cal.iris_tele_offset == 0);

    /* 8. 4-point Steffen cubic interpolation accuracy & CLI commands (including AZ/AZSIZE/ZOOMMAG/IRISOFF). */
    assert(abs(lens_af_lookup(100, 2800) - 692) <= 1);
    assert(abs(lens_af_lookup(300, 2800) - 1110) <= 1);
    assert(lens_af_console("LENS AZ ON", 1, 1, 0, 0, sim_move) && cal.az_mode == AZ_MODE_ON);
    assert(lens_af_console("LENS AZSIZE 150", 1, 1, 0, 0, sim_move) && cal.az_target_permille == 150U);
    assert(lens_af_console("LENS ZOOMMAG 8000", 1, 1, 0, 0, sim_move) && cal.zoom_max_mag_permille == 8000U);
    assert(lens_af_console("LENS IRISOFF 25", 1, 1, 0, 0, sim_move) && cal.iris_tele_offset == 25);
    assert(lens_af_console("LENS STATUS", 0, 1, 0, 3U, sim_move));
    assert(lens_af_console("LENS TABLE", 0, 1, 0, 3U, sim_move));
    assert(lens_af_console("LENS CEXPORT", 0, 1, 0, 0, sim_move));
    assert(lens_af_console("LENS SAVE", 1, 1, 0, 0, sim_move));
    assert(lens_af_console("LENS DEFAULT", 1, 1, 0, 0, sim_move));
    assert(lens_af_is_enabled() && cal.n_zoom == 15U && cal.n_dist == 3U && cal.az_mode == AZ_MODE_AUTO);

    lens_af_console("LENS LIMIT 5201 2150", 1, 1, 0, 0, sim_move);
    assert(cal.max_steps[0] == 5200U);

    /* 8. Homing timeout safety abort if switch never triggers. */
    assert(lens_af_console("LENS LIMIT 1000 1000", 1, 1, 0, 0, sim_move));
    assert(lens_af_console("LENS HOMEDIR 1 -1", 1, 1, 0, 0, sim_move));
    assert(lens_af_limit_blocks(0, +10, 1U) == 1 && lens_af_limit_blocks(0, -10, 1U) == 0);
    assert(lens_af_limit_blocks(1, -10, 2U) == 1 && lens_af_limit_blocks(1, +10, 2U) == 0);
    assert(lens_af_console("LENS HOME", 1, 1, 0, 0, sim_move));
    for (unsigned int k = 0; k < 200 && lens_af_is_homing(); ++k) {
        lens_af_poll(tick += 17U, 1, sim_busy, 0U, 0, 0, sim_move);
        sim_complete(0); sim_complete(1);
    }
    assert(!lens_af_is_homing() && !lens_af_is_homed() && lens_af_init_failed());

    puts("PASS: builtin 15x2 C calibration, target-size auto-zoom, 3m extrapolation, sky-timeout, backlash, cubic AF");
    return 0;
}
