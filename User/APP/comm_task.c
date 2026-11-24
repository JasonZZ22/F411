#include "comm_task.h"
#include "control_task.h"
#include "protocol.h"
#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

extern UART_HandleTypeDef huart6;
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim4;

#define USART6_RX_DMA_SIZE 256u
/* R5 = 300 kΩ、R6 = 100 kΩ，PA4 上的电压为 7V 电源网的 1/4。 */
#define BATTERY_DIVIDER_RATIO 4u
#define ADC_VREF_MV 3300u
#define ADC_FULL_SCALE 4095u
#define BATTERY_SAMPLE_PERIOD_MS 20u
#define BATTERY_ADC_TIMEOUT_MS 5u
#define BATTERY_ALARM_THRESHOLD_MV 3700u
/* 蜂鸣器总开关：1 允许低压报警鸣响，0 静音；电压检测仍正常运行。 */
#define BUZZER_ENABLE 1u

#define RECORD_UART_SEND_ENABLE 1u
#define RECORD_PAYLOAD_SIZE 36u
#define RECORD_FRAME_SIZE (RECORD_PAYLOAD_SIZE + 7u)
#define RECORD_QUEUE_SIZE 4u
#define RECORD_UART_TIMEOUT_MS 10u

static volatile uint8_t s_rx_dma[USART6_RX_DMA_SIZE];
static volatile uint8_t s_restart_rx;
static uint16_t s_read_pos;
volatile battery_monitor_diag_t g_battery_monitor;
/* Keil Watch: 0 使用真实 ADC 电压，非 0 时用此毫伏值测试报警判断。 */
volatile uint32_t g_battery_test_voltage_mv;
volatile uint32_t g_record_uart_tx_count;
volatile uint32_t g_record_uart_tx_errors;

#if RECORD_UART_SEND_ENABLE
static uint8_t s_record_frames[RECORD_QUEUE_SIZE][RECORD_FRAME_SIZE];
static uint8_t s_record_read;
static uint8_t s_record_count;

static void put_le16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static void put_le32(uint8_t *dst, uint32_t value)
{
    put_le16(dst, (uint16_t)value);
    put_le16(dst + 2, (uint16_t)(value >> 16));
}

static uint16_t record_crc(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    while (len--) {
        crc ^= (uint16_t)*data++ << 8;
        for (uint32_t bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x8000u) ?
                (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t round_signed_to_wire(float scaled)
{
    return (uint16_t)(int16_t)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
}

static uint16_t angle_to_wire(float deg)
{
    const float scaled = deg * 10.0f;
    if (scaled > INT16_MAX) return INT16_MAX;
    if (scaled < INT16_MIN) return (uint16_t)INT16_MIN;
    return round_signed_to_wire(scaled);
}
#endif

void comm_queue_record_sample(uint32_t event_id, uint32_t sample_seq,
                              uint32_t elapsed_ms, const bmi088_vec3_t *gyro,
                              float accel_norm, const imu_attitude_t *attitude)
{
#if RECORD_UART_SEND_ENABLE
    float servo_angle[4];
    uint8_t frame[RECORD_FRAME_SIZE] = {0xA5u, 0x5Au, 0x02u, 0x10u, RECORD_PAYLOAD_SIZE};

    /* 控制任务优先级高于采样任务。一次复制最新发布的四路指令角。 */
    taskENTER_CRITICAL();
    for (uint32_t i = 0u; i < 4u; ++i) {
        servo_angle[i] = g_bench_diag.fin_angle_deg[i];
    }
    taskEXIT_CRITICAL();

    if (sample_seq != 0u) frame[3] = 0x11u;
    put_le32(frame + 5, event_id);
    put_le32(frame + 9, sample_seq);
    put_le32(frame + 13, elapsed_ms);
    /* BMI088 的 ±2000 °/s 量程在 0.1 °/s 的 int16 范围内。 */
    put_le16(frame + 17, round_signed_to_wire(gyro->x * 572.9577951f));
    put_le16(frame + 19, round_signed_to_wire(gyro->y * 572.9577951f));
    put_le16(frame + 21, round_signed_to_wire(gyro->z * 572.9577951f));
    put_le16(frame + 23, (uint16_t)(accel_norm * 100.0f + 0.5f));
    put_le16(frame + 25, RECORD_DURATION_MS);
    put_le16(frame + 27, angle_to_wire(attitude->pitch));
    put_le16(frame + 29, angle_to_wire(attitude->yaw));
    put_le16(frame + 31, angle_to_wire(attitude->roll));
    for (uint32_t i = 0u; i < 4u; ++i) {
        put_le16(frame + 33 + 2u * i, angle_to_wire(servo_angle[i]));
    }
    put_le16(frame + RECORD_FRAME_SIZE - 2u,
             record_crc(frame + 2, RECORD_FRAME_SIZE - 4u));

    taskENTER_CRITICAL();
    if (s_record_count < RECORD_QUEUE_SIZE) {
        const uint8_t pos = (s_record_read + s_record_count) % RECORD_QUEUE_SIZE;
        memcpy(s_record_frames[pos], frame, sizeof frame);
        s_record_count++;
    } else {
        g_record_uart_tx_errors++;
    }
    taskEXIT_CRITICAL();
#else
    (void)event_id;
    (void)sample_seq;
    (void)elapsed_ms;
    (void)gyro;
    (void)accel_norm;
    (void)attitude;
#endif
}

static void send_record_sample(void)
{
#if RECORD_UART_SEND_ENABLE
    uint8_t frame[RECORD_FRAME_SIZE];
    taskENTER_CRITICAL();
    if (s_record_count == 0u) {
        taskEXIT_CRITICAL();
        return;
    }
    memcpy(frame, s_record_frames[s_record_read], sizeof frame);
    s_record_read = (s_record_read + 1u) % RECORD_QUEUE_SIZE;
    s_record_count--;
    taskEXIT_CRITICAL();

    if (HAL_UART_Transmit(&huart6, frame, sizeof frame, RECORD_UART_TIMEOUT_MS) == HAL_OK) {
        g_record_uart_tx_count++;
    } else {
        taskENTER_CRITICAL();
        g_record_uart_tx_errors++;
        taskEXIT_CRITICAL();
    }
#endif
}

static void set_buzzer(uint8_t on)
{
    /* PB6/TIM4_CH1 经 Q2 驱动蜂鸣器；50% 占空比发出 4 kHz 音调。 */
    const uint32_t pulse = (BUZZER_ENABLE && on) ?
        (htim4.Init.Period + 1u) / 2u : 0u;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse);
}

static void monitor_battery(void)
{
    static uint32_t last_sample_ms;
    static uint32_t filtered_mv;
    static uint8_t filter_ready;
    uint32_t raw;
    uint32_t measured_mv;
    uint32_t alarm_mv;
    const uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - last_sample_ms) < BATTERY_SAMPLE_PERIOD_MS) return;
    last_sample_ms = now;

    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        g_battery_monitor.adc_valid = 0u;
        g_battery_monitor.adc_errors++;
        return;
    }
    if (HAL_ADC_PollForConversion(&hadc1, BATTERY_ADC_TIMEOUT_MS) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        g_battery_monitor.adc_valid = 0u;
        g_battery_monitor.adc_errors++;
        return;
    }
    raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    /* 12 位 ADC：V电源 = raw / 4095 * 3.3 V * 4。 */
    measured_mv = (raw * ADC_VREF_MV * BATTERY_DIVIDER_RATIO +
                   ADC_FULL_SCALE / 2u) / ADC_FULL_SCALE;
    if (!filter_ready) {
        filtered_mv = measured_mv;
        filter_ready = 1u;
    } else {
        filtered_mv = (filtered_mv * 3u + measured_mv + 2u) / 4u;
    }

    g_battery_monitor.adc_raw = (uint16_t)raw;
    g_battery_monitor.voltage_mv = filtered_mv;
    g_battery_monitor.sample_ms = now;
    g_battery_monitor.adc_valid = 1u;

    alarm_mv = g_battery_test_voltage_mv;
    if (alarm_mv == 0u) alarm_mv = filtered_mv;
    /* 整组电源严格低于 3.7 V 报警，高于 3.7 V 恢复；相等时保持原状态。 */
    if (!g_battery_monitor.low_voltage && alarm_mv < BATTERY_ALARM_THRESHOLD_MV) {
        g_battery_monitor.low_voltage = 1u;
        set_buzzer(1u);
    } else if (g_battery_monitor.low_voltage && alarm_mv > BATTERY_ALARM_THRESHOLD_MV) {
        g_battery_monitor.low_voltage = 0u;
        set_buzzer(0u);
    }
}

static HAL_StatusTypeDef start_rx(void)
{
    HAL_StatusTypeDef rc = HAL_UART_Receive_DMA(&huart6,
                                                (uint8_t *)s_rx_dma,
                                                USART6_RX_DMA_SIZE);
    if (rc == HAL_OK) {
        s_read_pos = 0;
        s_restart_rx = 0;
        /* Position polling needs neither half-transfer nor full-transfer events. */
        __HAL_DMA_DISABLE_IT(huart6.hdmarx, DMA_IT_HT);
    }
    return rc;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        g_target_debug.uart_error_count++;
        s_restart_rx = 1;
    }
}

void Comm_task(void)
{
    uint16_t write_pos;
    uint32_t last_rx_attempt_ms = 0u;
    uint8_t rx_retry = 0u;
    protocol_init();
    set_buzzer(0u);
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    for (;;) {
        send_record_sample();
        monitor_battery();
        if (s_restart_rx || huart6.RxState == HAL_UART_STATE_READY) {
            const uint32_t now = HAL_GetTick();
            if (rx_retry && (uint32_t)(now - last_rx_attempt_ms) < 100u) {
                protocol_update_timeout();
                osDelay(1);
                continue;
            }
            last_rx_attempt_ms = now;
            HAL_UART_AbortReceive(&huart6);
            g_target_debug.dma_restart_count++;
            rx_retry = start_rx() != HAL_OK;
            if (rx_retry) {
                protocol_update_timeout();
                osDelay(1);
                continue;
            }
        }
        /* DMA writes the circular buffer; the task owns the parser. */
        write_pos = USART6_RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
        if (write_pos >= USART6_RX_DMA_SIZE) write_pos = 0;
        while (s_read_pos != write_pos) {
            protocol_feed(s_rx_dma[s_read_pos]);
            s_read_pos = (uint16_t)((s_read_pos + 1u) % USART6_RX_DMA_SIZE);
        }
        protocol_update_timeout();
        osDelay(1);
    }
}
