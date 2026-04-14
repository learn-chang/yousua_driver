#include "board.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "hpm_debug_console.h"
#include "hpm_sysctl_drv.h"
#include "hpm_pwmv2_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_trgm_drv.h"
#include "hpm_adc.h"
#include "hpm_mcl_abz.h"
#include "hpm_l1c_drv.h"  

#if defined(HPMSOC_HAS_HPMSDK_QEI)
#include "hpm_qei_drv.h"
#endif
#if defined(HPMSOC_HAS_HPMSDK_QEIV2)
#include "hpm_qeiv2_drv.h"
#endif

/* --- 宏定义 --- */
#define MOTOR_PWM              BOARD_BLDCPWM
#define MOTOR_PWM_CLOCK_NAME   BOARD_BLDC_QEI_CLOCK_SOURCE 

#define PWM_U_H         BOARD_BLDC_UH_PWM_OUTPIN 
#define PWM_U_L         BOARD_BLDC_UL_PWM_OUTPIN 
#define PWM_V_H         BOARD_BLDC_VH_PWM_OUTPIN 
#define PWM_V_L         BOARD_BLDC_VL_PWM_OUTPIN 

#define ADCU_INDEX 0
#define ADCV_INDEX 1
#define CURRENT_SET_TIME_MS    (200)

// --- 电流保护阈值设定 ---

// 【第一级：瞬间极端过流】 (比如碰线短路，0延迟，必须立刻断电)
#define INSTANT_MAX_CURRENT_LIMIT  (1200) // 约 10A 

// 【第二级：严重过载保护】 (比如猛烈起步或瞬间卡死，允许存在较短时间)
#define HIGH_CURRENT_LIMIT         (900)  // 约 7.5A
#define OVERCURRENT_TIME_TICKS_1   (1000) // 持续 1000 次中断 (50ms) 触发保护

// 【第三级：持续过载保护】 (比如负荷过重导致电机缓慢发热，允许存在较长时间)
#define CONTINUOUS_CURRENT_LIMIT   (600)  // 约 4.8A
#define OVERCURRENT_TIME_TICKS_2   (20000)// 持续 20000 次中断 (1秒) 触发保护
#if defined(HPMSOC_HAS_HPMSDK_QEI)
#define BLDC_MOTOR_QEI_BASE    BOARD_BLDC_QEI_BASE
#endif
#if defined(HPMSOC_HAS_HPMSDK_QEIV2)
#define BLDC_MOTOR_QEI_BASE    BOARD_BLDC_QEIV2_BASE
#endif

/* --- 全局变量 --- */
uint32_t motor_reload; 
volatile bool motor_fault = false; 

/* ADC DMA 接收缓存 */
volatile ATTR_PLACE_AT_FAST_RAM_WITH_ALIGNMENT(ADC_SOC_DMA_ADDR_ALIGNMENT) uint32_t adc_buff[3][BOARD_BLDC_ADC_PMT_DMA_SIZE_IN_4BYTES];
ATTR_PLACE_AT_FAST_RAM_INIT uint32_t adc_u_midpoint, adc_v_midpoint;

adc_type hpm_adc_u = {
    #if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    .adc_base.adc12 = BOARD_BLDC_ADC_U_BASE,
    #else
    .adc_base.adc16 = BOARD_BLDC_ADC_U_BASE,
    #endif
    .module = BOARD_BLDC_ADC_MODULE
};

adc_type hpm_adc_v = {
    #if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    .adc_base.adc12 = BOARD_BLDC_ADC_V_BASE,
    #else
    .adc_base.adc16 = BOARD_BLDC_ADC_V_BASE,
    #endif
    .module = BOARD_BLDC_ADC_MODULE
};

/* =======================================================
 * 1. 编码器 QEI 初始化与读取
 * ======================================================= */
#if defined(HPMSOC_HAS_HPMSDK_QEI)
void qei_init(void)
{
    trgm_output_t trgm_config = {0};
    qei_mode_config_t mode_config = {0};

    init_qei_trgm_pins();

    trgm_config.invert = false;
    trgm_config.input = BOARD_BLDC_QEI_TRGM_QEI_A_SRC;
    trgm_output_config(BOARD_BLDC_QEI_TRGM, TRGM_TRGOCFG_QEI_A, &trgm_config);
    trgm_config.input = BOARD_BLDC_QEI_TRGM_QEI_B_SRC;
    trgm_output_config(BOARD_BLDC_QEI_TRGM, TRGM_TRGOCFG_QEI_B, &trgm_config);

    mode_config.work_mode = qei_work_mode_abz;
    mode_config.z_count_inc_mode = qei_z_count_inc_on_phase_count_max;
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
    mode_config.z_cali_enable = false;
    mode_config.phcnt_idx = 0;
    qei_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
}
#endif

#if defined(HPMSOC_HAS_HPMSDK_QEIV2)
void qei_init(void)
{
    qeiv2_mode_config_t mode_config = {0};
    init_qei_trgm_pins();
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_a, false, qeiv2_filter_mode_delay, true, 100);
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_b, false, qeiv2_filter_mode_delay, true, 100);
    mode_config.work_mode = qeiv2_work_mode_abz;
    mode_config.spd_tmr_content_sel = qeiv2_spd_tmr_as_spd_tm;
    mode_config.z_count_inc_mode = qeiv2_z_count_inc_on_phase_count_max;
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
    mode_config.z_cali_enable = false;
    mode_config.z_cali_ignore_ab = false;
    mode_config.phcnt_idx = 0;
    qeiv2_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
}
#endif

float get_motor_angle(void)
{
    float theta = 0;
    hpm_mcl_abz_get_theta(BLDC_MOTOR_QEI_BASE, BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV,
                          ((MCL_PI * 2) / BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV), &theta);
    return theta;
}

void init_trigger_mux(TRGM_Type * ptr)
{
    trgm_output_t trgm_output_cfg;
    trgm_output_cfg.invert = false;
    trgm_output_cfg.type   = trgm_output_same_as_input;
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
}

void init_trigger_cfg(uint8_t trig_ch, bool inten)
{
    adc_pmt_config_t pmt_cfg;
    pmt_cfg.module = BOARD_BLDC_ADC_MODULE;
#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.trig_ch   = trig_ch;
    pmt_cfg.config.adc12.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc12.inten[0] = inten;
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
#else
    pmt_cfg.config.adc16.trig_ch   = trig_ch;
    pmt_cfg.config.adc16.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc16.inten[0] = inten;
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
#else
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
}

void adc_init(void)
{
    adc_config_t cfg;
    adc_channel_config_t ch_cfg;
    cfg.module = BOARD_BLDC_ADC_MODULE;
    hpm_adc_init_default_config(&cfg);

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
    cfg.config.adc12.res            = adc12_res_12_bits;
    cfg.config.adc12.conv_mode      = adc12_conv_mode_preemption;
    cfg.config.adc12.diff_sel       = adc12_sample_signal_single_ended;
    cfg.config.adc12.adc_clk_div    = adc12_clock_divider_3;
    cfg.config.adc12.sel_sync_ahb   = false;
    cfg.config.adc12.adc_ahb_en = true;

    cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#else
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
    cfg.config.adc16.res            = adc16_res_16_bits;
    cfg.config.adc16.conv_mode      = adc16_conv_mode_preemption;
    cfg.config.adc16.adc_clk_div    = adc16_clock_divider_4;
    cfg.config.adc16.sel_sync_ahb   = false;
    cfg.config.adc16.adc_ahb_en = true;

    cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#endif

    ch_cfg.module = BOARD_BLDC_ADC_MODULE;
    hpm_adc_init_channel_default_config(&ch_cfg);
#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    ch_cfg.config.adc12_ch.diff_sel      = adc12_sample_signal_single_ended;
    ch_cfg.config.adc12_ch.sample_cycle  = 15;
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_U_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_U;
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#else
    ch_cfg.config.adc16_ch.sample_cycle  = 20;
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_U_BASE;
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_U;
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#endif

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
    init_trigger_cfg(BOARD_BLDC_ADC_TRG, true); // 依靠 DMA

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC16
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_TRG);
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_V_BASE, BOARD_BLDC_ADC_TRG);
#endif

    hpm_adc_init_pmt_dma(&hpm_adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
    hpm_adc_init_pmt_dma(&hpm_adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));

    hpm_adc_enable_interrupts(&hpm_adc_u, BOARD_BLDC_ADC_TRIG_FLAG);
}

void motor_adc_midpoint(void)
{
    uint32_t adc_u_sum = 0;
    uint32_t adc_v_sum = 0;
    uint32_t times = 0;
    do {
        if (l1c_dc_is_enabled()) {
            l1c_dc_invalidate((uint32_t)adc_buff, sizeof(adc_buff));
        }
        
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
        adc_v_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[1][BOARD_BLDC_ADC_TRG*4]);
        times++;
        board_delay_ms(1);
        if (times >= CURRENT_SET_TIME_MS) {
            break;
        }
    } while (1);
    
    adc_u_midpoint = adc_u_sum / CURRENT_SET_TIME_MS;
    adc_v_midpoint = adc_v_sum / CURRENT_SET_TIME_MS;
}

int32_t get_current_u(void) {
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCU_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_u_midpoint;
}
int32_t get_current_v(void) {
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCV_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_v_midpoint;
}

void bdc_pwm_init(uint32_t freq_hz)
{
    uint32_t bus_freq = clock_get_frequency(MOTOR_PWM_CLOCK_NAME);
    motor_reload = bus_freq / freq_hz - 1;

    pwmv2_deinit(MOTOR_PWM);

    pwmv2_cmp_config_t cmp_cfg[2] = {0};
    pwmv2_pair_config_t pwm_cfg = {0};

    cmp_cfg[0].cmp = motor_reload; 
    cmp_cfg[0].enable_half_cmp = false;
    cmp_cfg[0].enable_hrcmp = false;
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
    
    cmp_cfg[1].cmp = motor_reload;
    cmp_cfg[1].enable_half_cmp = false;
    cmp_cfg[1].enable_hrcmp = false;
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
    
    pwm_cfg.pwm[0].enable_output = true;
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = 100; 
    
    pwm_cfg.pwm[1].enable_output = true;
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = 100; 

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_1); 
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_1);  

    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
    
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);

    pwmv2_select_cmp_source(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
    pwmv2_set_trigout_cmp_index(MOTOR_PWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP);
    pwmv2_cmp_select_counter(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);

    pwmv2_shadow_register_unlock(MOTOR_PWM);
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), motor_reload, 0, false);
    
    uint32_t turn_on_zero  = motor_reload + 1; 
    uint32_t turn_off_zero = 0;
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false); 
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false); 
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false); 
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false); 
    
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
    pwmv2_shadow_register_lock(MOTOR_PWM);

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_0);
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_0, pwm_reload_update_on_reload);

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_1);
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_1, pwm_reload_update_on_reload);

    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
    
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);

    pwmv2_enable_multi_counter_sync(MOTOR_PWM, 0x03);
    pwmv2_start_pwm_output_sync(MOTOR_PWM, 0x03);
}

void bdc_set_duty(float duty_percent)
{
    uint32_t duty_u, duty_v, turn_on, turn_off;

    if (duty_percent > 90.0f) duty_percent = 90.0f;
    if (duty_percent < -90.0f) duty_percent = -90.0f;

    float u_percent = 50.0f + (duty_percent / 2.0f);
    float v_percent = 50.0f - (duty_percent / 2.0f);

    pwmv2_shadow_register_unlock(MOTOR_PWM);

    duty_u = (uint32_t)((motor_reload * u_percent) / 100.0f);
    turn_on  = (motor_reload - duty_u) / 2;
    turn_off = (motor_reload + duty_u) / 2;
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on, 0, false);
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off, 0, false);

    duty_v = (uint32_t)((motor_reload * v_percent) / 100.0f);
    turn_on  = (motor_reload - duty_v) / 2;
    turn_off = (motor_reload + duty_v) / 2;
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on, 0, false);
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off, 0, false);

    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);

    pwmv2_shadow_register_lock(MOTOR_PWM);
    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
}

typedef struct {
    float theta_last;
    float speed_last;
    float theta_sigma;
    float ts_sigma;
} MT_Speed_Calc_t;

MT_Speed_Calc_t mt_calc = {0.0f, 0.0f, 0.0f, 0.0f};

volatile float motor_position_rad = 0.0f;

float calculate_mt_speed(MT_Speed_Calc_t *mt, float current_theta, float dt)
{
    float current_speed;
    float theta_delta = current_theta - mt->theta_last;

    if (theta_delta > MCL_PI) {
        theta_delta -= (2.0f * MCL_PI);
    } else if (theta_delta < -MCL_PI) {
        theta_delta += (2.0f * MCL_PI);
    }
    motor_position_rad += theta_delta; 

    mt->ts_sigma += dt;
    mt->theta_sigma += theta_delta;
    
    if (current_theta != mt->theta_last) {
        current_speed = mt->theta_sigma / mt->ts_sigma;
        mt->ts_sigma = 0.0f;
        mt->theta_sigma = 0.0f;
    } else {
        current_speed = mt->speed_last;
        if (mt->ts_sigma > 0.05f) { 
            current_speed = 0.0f;
            mt->ts_sigma = 0.0f;
            mt->theta_sigma = 0.0f;
        }
    }
    mt->speed_last = current_speed;
    mt->theta_last = current_theta;
    return current_speed;
}

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float integral_limit;
    float output_limit;
    float last_error;
    float last_output; 
} PID_Controller_t;

float PID_Compute(PID_Controller_t *pid, float target, float current)
{
    float error = target - current;
    float p_out = pid->kp * error;

    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
                      (pid->last_output <= -pid->output_limit && error < 0);
    
    if (!is_clamped) {
        pid->integral += (pid->ki * error);
    }

    if (pid->integral > pid->integral_limit) pid->integral = pid->integral_limit;
    if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    
    float d_out = pid->kd * (error - pid->last_error);
    pid->last_error = error;

    float output = p_out + pid->integral + d_out;

    if (output > pid->output_limit)  output = pid->output_limit;
    if (output < -pid->output_limit) output = -pid->output_limit;

    pid->last_output = output;
    return output;
}

volatile float target_position_rad = 0.0f; // 目标位置 (单位: 弧度)
volatile float target_speed_rad_s = 0.0f;  // 目标速度 (内环设定值)
volatile float current_duty = 0.0f;        
volatile float motor_speed_rad_s = 0.0f;  

PID_Controller_t pos_pid = {
    .kp = 2.5f, .ki = 0.0f, .kd = 0.1f, 
    .integral = 0.0f, .integral_limit = 0.0f, 
    .output_limit = 40.0f, 
    .last_error = 0.0f, .last_output = 0.0f
};

PID_Controller_t speed_pid = {
    .kp = 0.8f, .ki = 0.05f, .kd = 0.0f,
    .integral = 0.0f, .integral_limit = 50.0f, .output_limit = 90.0f,
    .last_error = 0.0f, .last_output = 0.0f
};


SDK_DECLARE_EXT_ISR_M(BOARD_BLDC_ADC_IRQn, isr_adc)

float current_v,current_u;
void isr_adc(void)
{
    uint32_t status = hpm_adc_get_status_flags(&hpm_adc_u);
    if (status & BOARD_BLDC_ADC_TRIG_FLAG) 
    {
        hpm_adc_clear_status_flags(&hpm_adc_u, BOARD_BLDC_ADC_TRIG_FLAG);
        if (l1c_dc_is_enabled()) {
            l1c_dc_invalidate((uint32_t)adc_buff, sizeof(adc_buff));
        }
        int32_t curr_u = get_current_u();
        int32_t curr_v = get_current_v();
        current_v = curr_v;
        current_u = curr_u;

        int32_t max_curr = (abs(curr_u) > abs(curr_v)) ? abs(curr_u) : abs(curr_v);
     if (max_curr > INSTANT_MAX_CURRENT_LIMIT) 
        {
            bdc_set_duty(0.0f);
            motor_fault = true;
            return;
        }

        static uint32_t overload_counter_fast = 0; 
        
        if (max_curr > HIGH_CURRENT_LIMIT) 
        {
            overload_counter_fast++;
            if (overload_counter_fast > OVERCURRENT_TIME_TICKS_1) 
            {
                bdc_set_duty(0.0f);   
                motor_fault = true;   
                return;  
            }
        } 
        else 
        {
            if (overload_counter_fast > 0) overload_counter_fast--; 
        }



        static uint32_t overload_counter_slow = 0;       
        if (max_curr > CONTINUOUS_CURRENT_LIMIT) 
        {
            overload_counter_slow++;
            if (overload_counter_slow > OVERCURRENT_TIME_TICKS_2) 
            {
                bdc_set_duty(0.0f);   
                motor_fault = true;   
                return;  
            }
        } 
        else 
        {
            if (overload_counter_slow > 0) overload_counter_slow--; 
        }

        if (!motor_fault) {
            float raw_speed = calculate_mt_speed(&mt_calc, get_motor_angle(), 0.00005f);
            motor_speed_rad_s = (motor_speed_rad_s * 0.7f) + (raw_speed * 0.3f);
            
            static uint16_t speed_loop_div = 0;
            static uint16_t pos_loop_div = 0; 
            
            if (++speed_loop_div >= 20) { 
                speed_loop_div = 0;
                
                if (++pos_loop_div >= 10) 
                {
                    pos_loop_div = 0;
                    target_speed_rad_s = PID_Compute(&pos_pid, target_position_rad, motor_position_rad);
                }
                current_duty = PID_Compute(&speed_pid, target_speed_rad_s, motor_speed_rad_s);
                
                bdc_set_duty(current_duty);
            }
        }
    }
}

int main(void)
{
    board_init();
    init_pwm_pins(MOTOR_PWM); 
    init_adc_bldc_pins();
    adc_init();
    qei_init();
    
    bdc_pwm_init(20000);
    bdc_set_duty(0.0f);     
    board_delay_ms(50); 
    
    motor_adc_midpoint();
    float initial_theta = get_motor_angle();// 1. 先读一次当前真实角度
    mt_calc.theta_last = initial_theta;
    mt_calc.speed_last = 0.0f;
    mt_calc.theta_sigma = 0.0f;
    mt_calc.ts_sigma = 0.0f;

    speed_pid.integral = 0.0f;
    speed_pid.last_error = 0.0f;
    pos_pid.integral = 0.0f;
    pos_pid.last_error = 0.0f;
    motor_position_rad = 0.0f; // 初始化上电位置为绝对 0 点
    
    intc_m_enable_irq_with_priority(BOARD_BLDC_ADC_IRQn, 1);
    target_position_rad = 10.0f * 2.0f * MCL_PI; 

    while (1) {
        if (motor_fault) 
        {
            printf("FAULT: Overcurrent Detected! System Locked.\n");
        } 
        else
        {
            printf("%f, %f, %f, %f,%f,%f\n",motor_position_rad, target_position_rad, motor_speed_rad_s, current_duty,current_v,current_u);                
        }            
         board_delay_ms(50);
    }
    return 0;
}