#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "MS41908.h"
#include "lens_app.h"
#include "lens_autofocus.h"
#include "remote_can.h"
#include "rs485_motor.h"
#define dac8830_range 20000.0f
#define dac8830_shifting 10000.0f
#define DEBUG_LINE_SIZE 128U
extern int16_t ZeroCode[2];
void dac8830_init(void);
void dac8830_write_data1(uint16_t code);
void dac8830_write_data2(uint16_t code);
int dac8830_last_status(void);
int debug_console_readline(char *line);
uint32_t debug_console_rx_dropped(void);
uint32_t debug_console_tx_dropped(void);
void board_diag_status(void);
int board_diag_led(const char *mode);
void delay_ms(uint32_t ms);
static int track_sensor_queries,track_can_queries,track_vision_queries,track_gimbal_queries,remote_online_mock,remote_motion_mock,remote_auto_mock,range_target_triggers;
static uint8_t af_wants_range_mock, last_az_gate;
static uint32_t manual_zoom_calls;
static uint8_t mock_iris_af_en, mock_lens_init, mock_lens_fail;
static uint16_t mock_iris_af_target;
static unsigned int rsstat_reads,rsstat_resets;
int sensors_command(const char *line) { if (!strcmp(line,"IMU STATUS")) {++track_sensor_queries;return 1;} return 0; }
void sensors_range_target(uint8_t valid) { if (valid) ++range_target_triggers; }
void rs485_motor_init(void) {}
void rs485_motor_poll(void) {}
int rs485_motor_command(char *line) { (void)line; return 1; }
void rs485_remote_stop(void) {}
void rs485_remote_poll(void) {}
void rs485_remote_diagnostics(void) {}
void rs485_remote_statistics(uint8_t reset) { if (reset) ++rsstat_resets; else ++rsstat_reads; }
int remote_can_online(void) { return remote_online_mock; }
void remote_can_init(void) {}
void remote_can_poll(void) {}
int remote_can_motion_enabled(void) { return remote_motion_mock; }
int remote_can_auto_active(void) { return remote_auto_mock; }
int gimbal_control_console(const char *s,int allow) { (void)allow;if (!strcmp(s,"GIMBAL STATUS")) {++track_gimbal_queries;return 1;}return 0; }
static int vision_suspended;
void vision_uart_suspend(void) { vision_suspended = 1; }
void vision_uart_init(void) { vision_suspended = 0; }
void vision_uart_poll(void) {}
void vision_uart_diagnostics(void) {++track_vision_queries;}
void remote_can_diagnostics(void) {++track_can_queries;}
void remote_can_laser_off(void) {}
void remote_can_emergency(void) { lens_remote_stop(1); }
#define LENS_ZOOM_LIM_GPIO_Port 0
#define LENS_ZOOM_LIM_Pin 12
#define LENS_FOCUS_LIM_GPIO_Port 0
#define LENS_FOCUS_LIM_Pin 11
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
static int mock_lim_pins[2] = {1, 1}; /* 1=HIGH(not at limit), 0=LOW(0V limit hit) */
static int HAL_GPIO_ReadPin(int port, int pin) { (void)port; return pin == LENS_ZOOM_LIM_Pin ? mock_lim_pins[0] : mock_lim_pins[1]; }
typedef int (*lens_move_fn_t)(unsigned int motor, int32_t signed_steps);
static int32_t af_reported_steps[2];
void lens_af_init(void) {}
void lens_af_on_steps(unsigned int motor, int32_t signed_steps)
{
    if (motor < 2U) af_reported_steps[motor] += signed_steps;
}
void lens_af_on_limit_hit(unsigned int motor) { (void)motor; }
void lens_af_on_fault(void) {}
void lens_af_on_manual_zoom(uint32_t now) { (void)now; ++manual_zoom_calls; }
void lens_af_on_manual_focus(uint32_t now) { (void)now; }
void lens_af_set_iris(uint8_t enabled, uint16_t target) { mock_iris_af_en = enabled; mock_iris_af_target = target; }
void lens_af_on_stop(void) {}
int lens_af_limit_blocks(unsigned int motor, int32_t steps, uint8_t lim) { (void)motor; (void)steps; (void)lim; return 0; }
int32_t lens_af_clamp_move(unsigned int motor, int32_t steps) { (void)motor; return steps; }
int32_t lens_af_limit_zoom_step(int32_t steps, uint8_t cap) { (void)cap; return steps; }
void lens_af_set_zoom_inflight(int32_t steps) { (void)steps; }
void lens_af_poll(uint32_t now, uint8_t conn, uint8_t busy, uint8_t lim, uint8_t inh, uint8_t az_gate, lens_move_fn_t fn)
{ (void)now; (void)conn; (void)busy; (void)lim; (void)inh; last_az_gate = az_gate; (void)fn; }
uint8_t lens_af_is_homed(void) { return 0; }
uint8_t lens_af_is_enabled(void) { return 0; }
uint8_t lens_af_is_homing(void) { return 0; }
uint8_t lens_af_is_initializing(void) { return mock_lens_init; }
uint8_t lens_af_init_failed(void) { return mock_lens_fail; }
uint8_t lens_af_wants_range(void) { return af_wants_range_mock; }
int lens_af_console(const char *line, int allow, uint8_t conn, uint8_t busy, uint8_t lim, lens_move_fn_t fn)
{ (void)line; (void)allow; (void)conn; (void)busy; (void)lim; (void)fn; return 0; }
static int quiet_printf(const char *fmt, ...);
#define printf quiet_printf
#include "lens_app_under_test.c"
#undef printf

MockTimer mock_timer;
int16_t ZeroCode[2];
static struct ms41908m_dev_s device;
static uint32_t tick, phase_us;
static unsigned int actual_steps[2], requested[2], enabled[2];
static uint16_t dac_codes[2], registers[64];
static int wire_ok = 1, iris_power, led_a, led_b;
static char response[1024];
static unsigned int adc_reads, diag_calls;
static int spi_failed;
static int health_reports, led_test_mode;
void board_diag_status(void) { ++health_reports; }
int board_diag_led(const char *mode)
{
    if (!strcmp(mode, "AUTO")) led_test_mode = 0;
    else if (!strcmp(mode, "LOW")) led_test_mode = 1;
    else if (!strcmp(mode, "HIGH")) led_test_mode = 2;
    else return 0;
    return 1;
}
void dac8830_init(void) {}
int dac8830_last_status(void) { return spi_failed; }
int debug_console_readline(char *line) { (void)line; return 0; }
uint32_t debug_console_rx_dropped(void) { return 0; }
uint32_t debug_console_tx_dropped(void) { return 0; }

static int quiet_printf(const char *fmt, ...)
{
    va_list args;
    int n;
    va_start(args, fmt); n = vsnprintf(response, sizeof(response), fmt, args); va_end(args);
    return n;
}
uint32_t HAL_GetTick(void) { return tick; }
esp_err_t ms41908m_init(const ms41908m_config_t *cfg, ms41908m_handle_t *out)
{
    (void)cfg;
    memset(&device, 0, sizeof(device));
    device.spwm_ctrl_cache = 0x3C0A;
    registers[MS41908M_REG_SPWM_CTRL] = device.spwm_ctrl_cache;
    registers[MS41908M_REG_HALL_BIAS] = 0x8200;
    *out = &device; return ESP_OK;
}
esp_err_t ms41908m_read_reg(ms41908m_handle_t h, uint8_t a, uint16_t *v)
{ (void)h; *v = wire_ok ? registers[a] : 0; return ESP_OK; }
esp_err_t ms41908m_write_reg(ms41908m_handle_t h, uint8_t a, uint16_t v)
{ (void)h; registers[a] = v; return ESP_OK; }
void delay_ms(uint32_t ms) { tick += ms; }
esp_err_t ms41908m_motor_stop(ms41908m_handle_t h, ms41908m_motor_t m)
{ (void)h; requested[m] = 0; return ESP_OK; }
esp_err_t ms41908m_motor_set_enable(ms41908m_handle_t h, ms41908m_motor_t m, bool en)
{ (void)h; enabled[m] = en; return ESP_OK; }
esp_err_t ms41908m_motor_set_period(ms41908m_handle_t h, ms41908m_motor_t m, uint16_t p)
{ (void)h; (void)m; assert(p == 600); return ESP_OK; }
esp_err_t ms41908m_motor_move_steps(ms41908m_handle_t h, ms41908m_motor_t m, uint8_t steps,
    ms41908m_dir_t dir, ms41908m_micro_t micro, uint8_t a, uint8_t b)
{
    (void)h; (void)dir;
    assert(micro == MS41908M_MICRO_256 && a == 0xA0 && b == 0xA0);
    assert(steps > 0 && steps <= 16);
    requested[m] = steps; enabled[m] = 1; return ESP_OK;
}
esp_err_t ms41908m_iris_stop(ms41908m_handle_t h) { (void)h; return ESP_OK; }
esp_err_t ms41908m_iris_set_enable(ms41908m_handle_t h, bool en) { (void)h; iris_power = en; return ESP_OK; }
esp_err_t ms41908m_iris_closed_loop_init(ms41908m_handle_t h, uint8_t offset)
{ (void)h; assert(offset == 130); return ESP_OK; }
esp_err_t ms41908m_iris_set_target(ms41908m_handle_t h, uint16_t target)
{ (void)h; assert(target <= 1023); return ESP_OK; }
uint16_t MS41908_Iris_ReadAdc(void) { ++adc_reads; return 300; }
esp_err_t ms41908m_iris_get_adc(ms41908m_handle_t h, uint16_t *adc)
{ (void)h; ++adc_reads; *adc = 300; return ESP_OK; }
void MS41908_Diagnostics(void) { ++diag_calls; }
esp_err_t ms41908m_led_set(ms41908m_handle_t h, ms41908m_led_t led, bool on)
{ (void)h; if (led == MS41908M_LED_A) led_a = on; else led_b = on; return ESP_OK; }
void dac8830_write_data1(uint16_t n) { dac_codes[0] = n; }
void dac8830_write_data2(uint16_t n) { dac_codes[1] = n; }
static void send(const char *s)
{
    char line[240];
    strcpy(line, s); response[0] = 0; command(line);
}
static void advance(uint32_t us)
{
    static uint32_t fraction;
    unsigned int m;
    phase_us += us;
    fraction += us; tick += fraction / 1000; fraction %= 1000;
    while (phase_us >= 16666) {
        phase_us -= 16666; mock_timer.SR |= TIM_SR_UIF;
        for (m = 0; m < 2; ++m) if (enabled[m]) actual_steps[m] += requested[m];
    }
    mock_timer.CNT = phase_us;
    lens_app_poll();
}
static void run_until_idle(void)
{
    unsigned int n;
    for (n = 0; motor_busy() && n < 120000; ++n) advance(100);
    assert(!motor_busy());
}
int main(void)
{
    unsigned int n;
    uint32_t before;
    assert(lens_app_led_state() == LENS_LED_INIT); /* before lens_app_init */
    wire_ok = 1; mock_lens_init = 1U; lens_app_init();
    assert(vision_suspended == 1 && lens_app_led_state() == LENS_LED_INIT);
    send("M1 100"); assert(strstr(response, "BUSY INIT") && !motor_busy());
    assert(lens_remote_command(3, 0) == 3 && iris_enabled); /* blocked during boot init */
    mock_lens_init = 0U; advance(1000);
    assert(vision_suspended == 0 && connected && iris_enabled && iris_power && iris_target==600);
    assert(lens_app_led_state() == LENS_LED_READY);
    assert((lens_remote_flags() & 4U) && lens_remote_iris()==600);
    mock_lens_fail = 1U;
    assert(lens_app_led_state() == LENS_LED_FAULT);
    mock_lens_fail = 0U;
    assert(lens_app_led_state() == LENS_LED_READY);
    lens_remote_stop(1);
    assert(iris_enabled && iris_power); /* CAN stop/disconnect preserves boot IRIS 600 */
    wire_ok = 0; lens_app_init();
    assert(lens_app_led_state() == LENS_LED_FAULT); /* offline MS41908 -> solid fault LED */
    send("HEALTH"); assert(health_reports == 1);
    send("LED LOW"); assert(led_test_mode == 1 && strstr(response, "OK"));
    send("LED HIGH"); assert(led_test_mode == 2 && strstr(response, "OK"));
    send("LED BAD"); assert(led_test_mode == 2 && strstr(response, "ERR"));
    send("LED AUTO"); assert(led_test_mode == 0);
    assert(!connected && !iris_enabled && !iris_power);
    send("M1 100"); assert(!motor_busy() && strstr(response, "ERR OFFLINE"));
    send("DIAG"); assert(diag_calls == 1);
    send("READ 0x20"); assert(strstr(response, "REG 20=0000"));
    send("LINKTEST"); assert(strstr(response, "FAIL") && !connected && !iris_power);
    send("IRIS 200"); assert(!iris_enabled);
    send("IRCUT OPEN"); assert(!ircut_active);
    send("DAC AB 10000"); assert(dac_codes[0] == 65535 && dac_codes[1] == 65535);
    send("DAC A -10000"); assert(dac_codes[0] == 0 && dac_codes[1] == 65535);
    send("DAC AB 10001"); assert(dac_codes[0] == 0);
    wire_ok = 1; send("CONNECT"); assert(connected && !iris_enabled && !enabled[0] && !enabled[1]);
    send("LINKTEST"); assert(strstr(response, "PASS") && !connected && registers[4] == 0x8200);
    send("CONNECT"); assert(connected);
    send("STATUS"); assert(adc_reads == 0 && !iris_power);
    send("M1 0"); assert(!motor_busy());
    send("M1 4097"); assert(!motor_busy());
    send("M1 -99999999999999999999999999"); assert(!motor_busy());
    send("M1 12x"); assert(!motor_busy());
    send("M1 12 extra"); assert(!motor_busy());
    send("step1 4096"); assert(step_count[0] == 4096);
    send("STEP2 0"); assert(step_count[1] == 100);
    /* Simulated driver repeats PSUM on every VD: this catches replay bugs.
     * ENDIS stays ON (holding excitation) to prevent MS41908 phase reset, then
     * drops PPW to 0x5050 after 3000 ms idle while PSUM stays 0 (no replay). */
    send("M1 4096"); send("M2 -517");
    send("HELP"); assert(!strcmp(response, "BUSY\r\n"));
    run_until_idle();
    assert(actual_steps[0] == 4096 && actual_steps[1] == 517);
    assert(enabled[0] && enabled[1] && !requested[0] && !requested[1]);
    for (n = 0; n < 32000; ++n) advance(100);
    assert(actual_steps[0] == 4096 && actual_steps[1] == 517);
    assert(enabled[0] && enabled[1]);
    assert(registers[MS41908M_REG_ALPHA_PPW] == 0x5050U && registers[MS41908M_REG_BETA_PPW] == 0x5050U);
    send("M1 10"); send("M1 20"); assert(jobs[0].remaining == 10);
    send("STOP"); assert(!motor_busy() && !enabled[0] && !enabled[1]);
    send("IRIS 1023"); assert(iris_enabled && iris_power && iris_target == 1023 && mock_iris_af_en == 1 && mock_iris_af_target == 1023);
    send("IRIS -1"); assert(iris_target == 1023);
    send("IRIS OFF"); assert(!iris_enabled && !iris_power && mock_iris_af_en == 0);
    before = adc_reads; send("STATUS"); assert(adc_reads == before && !iris_power);
    tick = 0xFFFFFF00U;
    send("IRCUT OPEN"); assert(ircut_active && !led_a && led_b);
    before = tick;
    while ((uint32_t)(tick - before) < 999U) advance(1000);
    assert(ircut_active);
    advance(1000); assert(!ircut_active && led_a && led_b);
    send("IRCUT CLOSE"); assert(ircut_active && led_a && !led_b);
    send("STOP"); assert(!ircut_active && led_a && led_b);
    send("DAC A 50 extra junk"); assert(strstr(response, "ERR"));
    send("M1 5 extra junk"); assert(!motor_busy());
    send("DAC A 600"); assert(dac_mv[0] == 600);
    spi_failed = 1; send("DAC A 1234");
    assert(strstr(response, "ERR SPI") && dac_mv[0] == 600);
    spi_failed = 0;
    /* Vary the polling gap up to 3 ms, including crossings of the VD edge. */
    memset(actual_steps, 0, sizeof(actual_steps));
    send("M1 701"); send("M2 1001");
    for (n = 0; motor_busy() && n < 20000; ++n) advance(100U + (n * 617U) % 2900U);
    assert(!motor_busy() && actual_steps[0] == 701 && actual_steps[1] == 1001);
    send("M1 100"); assert(motor_busy());
    advance(6000);
    assert(!motor_busy() && !enabled[0] && !enabled[1]);
    assert(strstr(response, "MOTOR_TIMING"));
    /* Remote lens mapping, PA2 release preserves static iris and DAC. */
    lens_remote_motion(0,0); /* clear timing inhibit through neutral */
    assert(lens_remote_command(2,200)==0 && iris_enabled);
    assert(lens_remote_command(5,777)==0 && dac_mv[0]==777);
    lens_remote_motion(8,1); advance(1000);
    assert(remote_motor==1 && remote_steps==8);
    lens_remote_motion(0,1);
    assert(!motor_busy() && iris_enabled && dac_mv[0]==777);
    /* Idle CAN heartbeat (steps=0) must NOT abort AF-started M2, while manual M2 stops AF M2. */
    assert(move(1, 40)); assert(jobs[1].state && !(remote_owned_mask & 2U));
    lens_remote_motion(0,0); assert(jobs[1].state); /* AF M2 survives idle CAN heartbeat */
    lens_remote_motion(5,1); assert(!jobs[1].state); /* manual M2 overrides AF immediately */
    lens_remote_motion(0,1);
    /* Releasing joystick mid-VD-chunk (state==3) finishes that chunk cleanly so AF pos matches hardware. */
    af_reported_steps[0] = 0; actual_steps[0] = 0;
    lens_remote_motion(8, 0);
    for (n = 0; jobs[0].state != 3U && n < 500; ++n) advance(100);
    assert(jobs[0].state == 3U && actual_steps[0] == 8);
    lens_remote_motion(0, 0); /* soft-cancel while state==3 */
    run_until_idle();
    assert(actual_steps[0] == 8 && af_reported_steps[0] == 8 && enabled[0]);
    lens_remote_motion(-6,0); assert(remote_motor==0 && remote_steps==-6);
    assert(lens_remote_command(4,1)==3); /* no IR-CUT pulse during joystick motion */
    lens_remote_stop(1); assert(iris_enabled && !remote_steps && !motor_busy());
    assert(lens_remote_command(5,10001)==1 && dac_mv[0]==777);
    remote_online_mock=1;send("TRACKSTAT");
    assert(track_sensor_queries && track_can_queries && track_vision_queries && track_gimbal_queries);
    af_wants_range_mock=1; remote_motion_mock=0; remote_auto_mock=1; range_target_triggers=0;
    advance(1000);
    assert(range_target_triggers >= 1); /* range stays enabled even when PA2 is released */
    assert(last_az_gate == (LENS_AZ_GATE_TRACK | LENS_AZ_GATE_SEARCH));
    remote_auto_mock=0; advance(100);
    assert(last_az_gate == 0U); /* manual F103 mode inhibits auto-zoom unless AZ ON */
    /* Manual zoom joystick (motor=0) soft-cancels auto-zoom M1 and triggers manual_zoom hold. */
    manual_zoom_calls = 0;
    assert(move(0, 32)); assert(jobs[0].state && !(remote_owned_mask & 1U));
    lens_remote_motion(8, 0);
    assert(!jobs[0].state);
    advance(1000);
    assert(manual_zoom_calls >= 1);
    lens_remote_motion(0, 0); run_until_idle();
    af_wants_range_mock=0;
    send("RSSTAT");send("RSSTAT RESET");assert(rsstat_reads==1 && rsstat_resets==1);
    assert(!remote_steps && dac_mv[0]==777);
    send("DAC A 123");assert(strstr(response,"BUSY REMOTE") && dac_mv[0]==777);
    puts("PASS: offline interlock, strict command ranges, dual VD motion (4096/517), no replay, STOP,");
    puts("      iris, IR-CUT expiry across tick wrap, strict tokens, DAC SPI failure, 3 ms poll jitter.");
    return 0;
}
