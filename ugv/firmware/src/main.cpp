// Mini UGV motor controller, ESP32 (WROOM-32 DevKit), ESP-IDF 5. Hardware only: decisions are in rover_core.h
#include "rover_core.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_periph.h"
#include "soc/io_mux_reg.h"
using namespace rover;
// ---- wiring
constexpr gpio_num_t STEP_L = GPIO_NUM_25, DIR_L = GPIO_NUM_26, STEP_R = GPIO_NUM_27, DIR_R = GPIO_NUM_13;
constexpr gpio_num_t EN = GPIO_NUM_33, EN_SENSE = GPIO_NUM_35, TMC_TX = GPIO_NUM_17, TMC_RX = GPIO_NUM_16;
constexpr adc_channel_t VBAT = ADC_CHANNEL_6;                         // GPIO 34
constexpr float DIVIDER = (100.f+15.f)/15.f;                          // 100 k over 15 k
constexpr bool INVERT_L = false, INVERT_R = true;                     // flip one if that side drives backwards
constexpr gpio_num_t RC_RX = GPIO_NUM_32, RC_TX = GPIO_NUM_23;          // to the ELRS receiver's TX and RX
constexpr uart_port_t HOST = UART_NUM_0, TMC = UART_NUM_1, RADIO = UART_NUM_2;
constexpr uint32_t TICKS = 2500000;                                   // step timer, Hz

class Wheel {                                                         // MCPWM makes the pulses, PCNT counts them signed by the DIR pin
public:
    void begin(gpio_num_t step, gpio_num_t dir, bool invert) {
        dir_ = dir; inv = invert; gpio_set_direction(dir, GPIO_MODE_INPUT_OUTPUT); gpio_set_level(dir, !inv);
        pcnt_unit_config_t u = {}; u.low_limit = -30000; u.high_limit = 30000; u.flags.accum_count = 1; ESP_ERROR_CHECK(pcnt_new_unit(&u, &unit));
        pcnt_chan_config_t c = {}; c.edge_gpio_num = step; c.level_gpio_num = dir; pcnt_channel_handle_t ch; ESP_ERROR_CHECK(pcnt_new_channel(unit, &c, &ch));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD));
        ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
        ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, 30000)); ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, -30000));      // needed for counting past the 16-bit limit
        ESP_ERROR_CHECK(pcnt_unit_enable(unit)); ESP_ERROR_CHECK(pcnt_unit_clear_count(unit)); ESP_ERROR_CHECK(pcnt_unit_start(unit));
        mcpwm_timer_config_t t = {}; t.group_id = 0; t.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT; t.resolution_hz = TICKS; t.count_mode = MCPWM_TIMER_COUNT_MODE_UP; t.period_ticks = 50000; t.flags.update_period_on_empty = 1; ESP_ERROR_CHECK(mcpwm_new_timer(&t, &timer));
        mcpwm_operator_config_t o = {}; o.group_id = 0; mcpwm_oper_handle_t op; ESP_ERROR_CHECK(mcpwm_new_operator(&o, &op)); ESP_ERROR_CHECK(mcpwm_operator_connect_timer(op, timer));
        mcpwm_comparator_config_t k = {}; k.flags.update_cmp_on_tez = 1; mcpwm_cmpr_handle_t cmp; ESP_ERROR_CHECK(mcpwm_new_comparator(op, &k, &cmp)); ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmp, 12));
        mcpwm_generator_config_t g = {}; g.gen_gpio_num = step; mcpwm_gen_handle_t gen; ESP_ERROR_CHECK(mcpwm_new_generator(op, &g, &gen));
        // low for 5 us, high for the rest: when the timer stops at zero the pin rests low and no edge is lost
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_LOW)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmp, MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
        PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[step]); PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[dir]);                                      // let the counter see our own outputs
    }
    void set(float v) {                                               // mm/s
        const bool f = v > 0;
        if (v == 0 || f != fwd) { if (on) { mcpwm_timer_start_stop(timer, MCPWM_TIMER_STOP_EMPTY); on = false; settle = 5; } if (v == 0) return; }
        if (settle > 0) { settle--; return; }                         // the last pulse finishes before DIR moves (slowest pulse is 20 ms)
        fwd = f; gpio_set_level(dir_, f != inv); mcpwm_timer_set_period(timer, uint32_t(TICKS/(fabsf(v)*STEPS_PER_MM)));
        if (!on) { mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP); on = true; }
    }
    long steps() const { int c = 0; pcnt_unit_get_count(unit, &c); return inv ? -c : c; }
private:
    pcnt_unit_handle_t unit = nullptr; mcpwm_timer_handle_t timer = nullptr; gpio_num_t dir_ = GPIO_NUM_NC; bool inv = false, fwd = true, on = false; int settle = 0;
};
class Driver {
public:
    explicit Driver(uint8_t a) : addr(a) {}
    bool read(uint8_t reg, uint32_t& v) {
        uint8_t f[4], r[12]; readFrame(f, addr, reg); uart_flush_input(TMC); uart_write_bytes(TMC, f, 4);
        return parseReply(r, uart_read_bytes(TMC, r, sizeof r, pdMS_TO_TICKS(8)), reg, v);
    }
    bool setup() {                                                    // IFCNT (register 2) counts the writes the driver accepted
        uint32_t a, b; if (!read(0x02, a)) return false;
        for (int i = 0; i < NCONF; i++) { uint8_t f[8]; const Reg c = config(i); writeFrame(f, addr, c.reg, c.val); uart_write_bytes(TMC, f, 8); uart_wait_tx_done(TMC, pdMS_TO_TICKS(10)); vTaskDelay(pdMS_TO_TICKS(2)); }
        return read(0x02, b) && uint8_t(b-a) == NCONF;
    }
    bool healthy() { uint32_t v; return read(0x00, v) && v == GCONF; }       // settings are lost in a brown-out
private:
    uint8_t addr;
};
static void openUart(uart_port_t p, int tx, int rx, int baud) {
    uart_config_t c = {}; c.baud_rate = baud; c.data_bits = UART_DATA_8_BITS; c.parity = UART_PARITY_DISABLE; c.stop_bits = UART_STOP_BITS_1; c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE; c.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(p, 512, 512, 0, nullptr, 0)); ESP_ERROR_CHECK(uart_param_config(p, &c)); ESP_ERROR_CHECK(uart_set_pin(p, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}
extern "C" void app_main() {
    gpio_set_level(EN, 1); gpio_set_direction(EN, GPIO_MODE_OUTPUT); gpio_set_direction(EN_SENSE, GPIO_MODE_INPUT);      // drivers off first
    openUart(HOST, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, 115200); openUart(TMC, TMC_TX, TMC_RX, 115200); openUart(RADIO, RC_TX, RC_RX, 420000);
    adc_oneshot_unit_handle_t adc; adc_oneshot_unit_init_cfg_t ac = {}; ac.unit_id = ADC_UNIT_1; ESP_ERROR_CHECK(adc_oneshot_new_unit(&ac, &adc));
    adc_oneshot_chan_cfg_t cc = {}; cc.atten = ADC_ATTEN_DB_12; cc.bitwidth = ADC_BITWIDTH_12; ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, VBAT, &cc));
    adc_cali_handle_t cali; adc_cali_line_fitting_config_t lc = {}; lc.unit_id = ADC_UNIT_1; lc.atten = ADC_ATTEN_DB_12; lc.bitwidth = ADC_BITWIDTH_12; lc.default_vref = 1100; ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&lc, &cali));
    static Wheel L, R; L.begin(STEP_L, DIR_L, INVERT_L); R.begin(STEP_R, DIR_R, INVERT_R);
    static Driver dl(0), dr(1); vTaskDelay(pdMS_TO_TICKS(200)); bool ok = dl.setup() & dr.setup(); int miss = 0;
    static Core core; int64_t last = esp_timer_get_time(); uint32_t check = 0, tell = 0, tele = 0; TickType_t wake = xTaskGetTickCount(); ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));      // a hang resets the chip, which turns the drivers off
    for (;;) {
        const int64_t us = esp_timer_get_time(); const uint32_t ms = uint32_t(us/1000); uint8_t b[64]; const int n = uart_read_bytes(HOST, b, sizeof b, 0); for (int i = 0; i < n; i++) core.feed(char(b[i]), ms);
        const int k = uart_read_bytes(RADIO, b, sizeof b, 0); for (int i = 0; i < k; i++) core.feedRadio(b[i], ms);
        int raw = 0, mv = 0; adc_oneshot_read(adc, VBAT, &raw); adc_cali_raw_to_voltage(cali, raw, &mv);
        const Out o = core.tick(ms, (us-last)/1e6f, mv*DIVIDER, gpio_get_level(EN_SENSE), ok); last = us;
        gpio_set_level(EN, !o.enable); L.set(o.left); R.set(o.right);
        if (ms-check > 1000) { check = ms; if (!ok) { ok = dl.setup() & dr.setup(); miss = 0; } else if (dl.healthy() & dr.healthy()) miss = 0; else if (++miss >= 3) ok = false; }
        if (ms-tell >= 50) { tell = ms; char s[64]; uart_write_bytes(HOST, s, core.report(s, sizeof s, ms, L.steps(), R.steps())); }
        if (ms-tele >= 500) { tele = ms; uint8_t f[12]; uart_write_bytes(RADIO, f, batteryFrame(f, core.battery())); }
        esp_task_wdt_reset(); xTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}
