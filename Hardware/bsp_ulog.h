/**
 * @file    bsp_ulog.h
 * @brief   USART2 (PD5=TX / PD6=RX) logger for BT10/serial recorder
 *
 * Output format: Kart-log-view v4 compatible 43-channel numeric CSV (no text header).
 * Open with kart_log_view HTML (expects >=43 numeric fields per line).
 *
 * Wiring:
 *   MCU PD5 (USART2_TX) -> BT10/UART module RX
 *   MCU PD6 (USART2_RX) -> module TX (optional)
 *   GND common, 230400 8N1
 */
#ifndef __BSP_ULOG_H
#define __BSP_ULOG_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "mecanum_chassis.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ULOG_ENABLE
#define ULOG_ENABLE           1
#endif

/* 50ms = 20Hz. Viewer DT is 20ms; 50ms is still fine for trajectory. */
#ifndef ULOG_PERIOD_MS
#define ULOG_PERIOD_MS        50u
#endif

/* Passive diagnostics: runtime OFF at boot; compile out to reclaim 56KB. */
#ifndef ULOG_PID_BURST_ENABLE
#define ULOG_PID_BURST_ENABLE  1
#endif

#ifndef ULOG_PID_BURST_CAPACITY
#define ULOG_PID_BURST_CAPACITY 2000u /* Rolling last 20s at 100Hz; live has no 20s limit. */
#endif

/* Parking-cache upload is optional diagnostics.  Keep it off in the normal
 * PID_Test firmware so a finished motion is not blocked by up to 2000 UART
 * frames; the browser already archives the continuous live stream. */
#ifndef ULOG_PID_PARKED_UPLOAD_ENABLE
#define ULOG_PID_PARKED_UPLOAD_ENABLE 0
#endif

/* BT10 must be configured to this same UART rate. */
#ifndef ULOG_BAUD_RATE
#define ULOG_BAUD_RATE 230400u
#endif

/* Give the external UART -> TF logger time to initialize.
 * This is only a startup delay; it is NOT a card-ready handshake. */
#ifndef ULOG_STARTUP_WAIT_MS
#define ULOG_STARTUP_WAIT_MS    2000u
#endif

/* Kart viewer: v_mps = raw * ULOG_PV */
#ifndef ULOG_PV
#define ULOG_PV               0.073632f
#endif

/* motor pulse/s -> m/s (matches PULSE_PER_METER=1750 in main.c) */
#ifndef ULOG_PULSE_PER_METER
#define ULOG_PULSE_PER_METER  1750.0f
#endif

typedef struct {
    uint8_t phase;
    uint8_t status;
    uint8_t action_index;
    uint8_t error;
    uint8_t plan_index;
    uint8_t plan_done;
    uint8_t finished;
    /* App confirmed FAULT/ABORTED and all motor commands/outputs are zero.
     * Allows final upload despite stale feedback; not proof of physical rest. */
    uint8_t terminal_outputs_stopped;
    float imu_yaw_deg;
} ULogAppSnapshot;

typedef struct {
    uint32_t timestamp_ms;
    float fl_target;
    float fl_actual;
    float fl_output;
    float fr_target;
    float fr_actual;
    float fr_output;
    float rl_target;
    float rl_actual;
    float rl_output;
    float rr_target;
    float rr_actual;
    float rr_output;
    float fl_i_out;
    float fr_i_out;
    float rl_i_out;
    float rr_i_out;
    /* Latest filtered VIN values.  Vbat_Poll updates these at 10 Hz; the
     * high-rate logger transports the most recent valid sample. */
    float driver_voltage;
    float board_voltage;
} ULogPidSample;

/* Parameter transport only. The application owns controller access and safety.
 * Axes 0..3 = FL/FR/RL/RR speed loops; 4..6 = X/Y/TH position loops. */
typedef struct {
    uint32_t id, revision;
    uint8_t write, axis;
    float kp, ki, kd;
    float period_ms, integral_max, output_max, deadzone, ff_gain;
} ULogPidRequest;
typedef struct {
    uint32_t revision;
    uint8_t editable;
    float kp, ki, kd, integral_max, output_max;
    float period_ms, ff_gain, deadzone, ff_min_speed, ramp, slew, lpf;
    float kick_step, kick_max, stuck_ratio;
} ULogPidValues;
typedef const char *(*ULogPidHandler)(const ULogPidRequest *, ULogPidValues *);
void ULog_SetPidHandler(ULogPidHandler handler);

/* PID_Test control is parsed in the logger main-loop and consumed by the
 * application main-loop.  The UART ISR only queues bytes. */
typedef enum {
    ULOG_PID_TEST_NONE = 0,
    ULOG_PID_TEST_RUN = 1,
    ULOG_PID_TEST_STOP = 2,
    ULOG_PID_TEST_RESET = 3,
    ULOG_PID_TEST_STATUS = 4,
    ULOG_PID_TEST_CONFIG = 5,
    ULOG_PID_TEST_ROUTE_CONFIG = 6,
    ULOG_PID_TEST_RING_CONFIG = 7,
    ULOG_PID_TEST_RING_CAL = 8,
    ULOG_PID_TEST_PICK_CONFIG = 9,
    ULOG_PID_TEST_MATERIAL_CONFIG = 10,
    ULOG_PID_TEST_MATERIAL_CAL = 11
} ULogPidTestCommand;
typedef struct {
    uint32_t id;
    uint8_t command;
    uint8_t action;
    uint16_t slow_speed_cmps;
    uint8_t slow_direction;
    uint32_t slow_duration_ms;
    uint16_t route_distance_cm;
    uint8_t ring_target, ring_mode;
    uint8_t pick_slot, pick_reverse, pick_clockwise;
    uint16_t ring_step_mm, ring_tolerance_px;
    float ring_matrix[4];
} ULogPidTestRequest;
uint8_t ULog_TakePidTestRequest(ULogPidTestRequest *request);
void ULog_ReplyPidTest(uint32_t id, const char *status, uint8_t state,
                       uint8_t reason, uint8_t action);
void ULog_ReplyPidTestSession(uint32_t id, const char *status, uint8_t state,
                              uint8_t reason, uint8_t action,
                              uint16_t session, uint32_t started_ms);
#ifdef ULOG_TEST
void ULog_TestRx(const char *text);
#endif

/* Init once per boot. Stop stays latched until MCU reset. */
void ULog_Init(void);
uint8_t ULog_IsRecording(void); /* Stream enabled, NOT a card-close ACK */
void ULog_Poll(const MecanumChassis_t *chassis);
void ULog_SetAppSnapshot(const ULogAppSnapshot *snapshot);
void ULog_Stop(void);            /* Stop UART stream only, NOT a TF file-close command */
/* Re-open a stopped diagnostic stream for the next PID_Test session. */
uint8_t ULog_Rearm(void);

/* Explicit passive diagnostics. Motor scheduler remains 1ms; existing speed
 * PID updates every 5ms. Start is parked-only. Final fault/abort upload may
 * instead use terminal_outputs_stopped held for 500ms. START runs live and
 * rolling cache until STOP or overall END; STOP freezes the last 20s. */
/* Returns non-zero only when a new capture was actually armed. */
uint8_t ULog_PidBurstStart(void);
void ULog_PidBurstStop(void);
uint8_t ULog_PidBurstActive(void);
void ULog_PidBurstSetParked(uint8_t parked);
void ULog_RxCpltCallback(void);
void ULog_ErrorCallback(void);
extern volatile uint32_t g_ulog_pid_realtime_dropped;
extern volatile uint32_t g_ulog_pid_quantized_clipped;
void ULog_PidBurstSampleIsr(const ULogPidSample *sample);
void ULog_PidBurstPoll(void);
extern volatile uint32_t g_ulog_pid_burst_overrun;

/* Inspect these counters in Keil Watch during diagnosis. */
extern volatile uint32_t g_ulog_tx_error_count;
extern volatile uint32_t g_ulog_format_error_count;
extern volatile uint16_t g_ulog_last_line_len;

void ULog_WriteRaw(const uint8_t *data, uint16_t len);
void ULog_Printf(const char *s);
UART_HandleTypeDef *ULog_GetHandle(void);
/* Called from the single HAL UART TX-complete callback. */
void ULog_TxCpltCallback(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_ULOG_H */
