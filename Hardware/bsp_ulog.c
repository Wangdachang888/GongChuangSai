/**
 * @file    bsp_ulog.c
 * @brief   USART2 PD5/PD6 -> BT10/serial link, Kart S3 viewer compatible 43-ch CSV
 *
 * Channel map used by kart_log_view:
 *   [0]  mode        chassis mode (0 speed / 1 position)
 *   [1]  phase       0 idle, 1 move, 2 turn, 4 done
 *   [2]  status      race state / square state
 *   [3]  action      route action index / square step
 *   [6]  error       race error code
 *   [7]  plan        task-plan index
 *   [9]  plan_done   task-plan completion flag
 *   [10]/[11] vx/vy  measured body velocity (m/s)
 *   [12]/[13] vx/vy  target body velocity (m/s)
 *   [16] yaw         chassis yaw (deg)
 *   [17] yawu        imu yaw (deg)
 *   [18] yrate       omega_target (deg/s)
 *   [19] v_tgt       target speed / PV   (viewer shows *PV as m/s)
 *   [20] v_act       actual speed / PV
 *   [32] ox          x (m)
 *   [33] oy          y (m)
 *   [34] odo         odometry path length (m)
 *   [35..37] target  FR/RL/RR target pulse/s (FL is [27])
 *   [38] maxout     maximum absolute wheel control output
 *   [39] elat        body-frame lateral error (m)
 *   [40]/[41] VIN    driver and board voltage (V)
 *   [42] herr        yaw error (deg)
 * Other channels filled with useful extras or 0.
 */
#include "bsp_ulog.h"

#if (ULOG_ENABLE != 0)

#include "app_mode.h"
#include "bsp_vbat.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static UART_HandleTypeDef s_huart2;
static uint8_t  s_inited;
static uint8_t  s_stream_enabled;
static uint8_t  s_end_sent;
static uint8_t  s_data_sent;
static uint8_t  s_tx_failed;
/* TX queue keeps UART transmission out of the application polling path. */
#define ULOG_TX_QUEUE_SIZE 4096u
#if !defined(ULOG_TEST) || defined(ULOG_ASYNC_TEST)
static uint8_t s_tx_queue[ULOG_TX_QUEUE_SIZE];
#endif
static volatile uint16_t s_tx_head;
static volatile uint16_t s_tx_tail;
static volatile uint16_t s_tx_inflight;
static volatile uint8_t s_tx_busy;
#if defined(ULOG_TEST)
#define ULOG_CRITICAL_ENTER() ((void)0)
#define ULOG_CRITICAL_EXIT()  ((void)0)
#else
#define ULOG_CRITICAL_ENTER() do { irq_state = __get_PRIMASK(); __disable_irq(); } while (0)
#define ULOG_CRITICAL_EXIT() __set_PRIMASK(irq_state)
#endif
static uint32_t s_init_ms;
static uint32_t s_last_ms;
/* Error counters visible in Keil Watch. Non-zero values require investigation. */
volatile uint32_t g_ulog_tx_error_count;
volatile uint32_t g_ulog_format_error_count;
volatile uint16_t g_ulog_last_line_len;
static float    s_odo;
static float    s_last_x;
static float    s_last_y;
static uint8_t  s_have_last;
static ULogAppSnapshot s_app_snapshot;
static uint8_t s_stop_requested;
volatile uint32_t g_ulog_pid_burst_overrun;
volatile uint32_t g_ulog_pid_realtime_dropped;
volatile uint32_t g_ulog_pid_quantized_clipped;

#if (ULOG_PID_BURST_ENABLE != 0)
/* 28 bytes/sample * 2000 = 56000 bytes. */
typedef struct { uint32_t ms; int16_t value[12]; } PidPacked;
typedef char PidPackedSizeCheck[(sizeof(PidPacked)==28u)?1:-1];
static volatile PidPacked s_pid_records[ULOG_PID_BURST_CAPACITY];
static volatile PidPacked s_pid_latest;
typedef struct { uint32_t ms; int16_t driver_cv; int16_t board_cv; uint16_t sequence; } PidVoltageLatest;
static volatile PidVoltageLatest s_pid_voltage_latest;
static uint16_t s_pid_voltage_sent_sequence;
typedef struct { uint32_t ms; int16_t value[4]; uint16_t sequence; } PidIoutLatest;
static volatile PidIoutLatest s_pid_iout_latest;
static uint16_t s_pid_iout_sent_sequence;
static volatile uint16_t s_pid_count, s_pid_sequence, s_pid_write_index;
static volatile uint32_t s_pid_overwritten;
static uint16_t s_pid_upload_index, s_pid_rt_sequence;
static volatile uint8_t s_pid_active, s_pid_div;
static uint8_t s_pid_arm_pending;
static uint8_t s_pid_pending, s_pid_upload_started, s_pid_parked;
static uint8_t s_pid_fault_reported;
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
static uint8_t s_pid_was_parked;
static uint32_t s_pid_parked_since;
#endif
#if !defined(ULOG_TEST)
static uint8_t s_rx_byte;
#endif
static volatile uint8_t s_rx_head, s_rx_tail, s_rx_overflow;
static uint8_t s_rx_queue[128];
static char s_rx_line[96];
static ULogPidHandler s_pid_handler;
static volatile uint8_t s_pid_test_pending;
static ULogPidTestRequest s_pid_test_request;
static char s_param_reply[384];
static uint16_t s_param_reply_len;
static char s_pid_test_reply[160];
static uint16_t s_pid_test_reply_len;
/* Raw START rejection is kept separate from PID_TEST replies because the
 * browser listens for the legacy #BTLOG,PID_REJECTED line. */
static char s_pid_line_reply[96];
static uint16_t s_pid_line_reply_len;
static uint8_t s_param_snapshot_axis=7u;
static uint8_t s_rx_len, s_rx_bad;
#endif

static uint8_t ulog_try_write(const uint8_t *data, uint16_t len, uint16_t reserve);

#if (ULOG_PID_BURST_ENABLE != 0)
static void ulog_queue_pid_rejection(const char *reason);
#endif

#if (ULOG_PID_BURST_ENABLE != 0)
static void ulog_queue_pid_rejection(const char *reason)
{
    int n;
    if (s_pid_line_reply_len) return;
    if (!reason) reason="busy";
    n=snprintf(s_pid_line_reply,sizeof(s_pid_line_reply),
               "#BTLOG,PID_REJECTED,%s\r\n",reason);
    if (n>0 && (size_t)n<sizeof(s_pid_line_reply))
        s_pid_line_reply_len=(uint16_t)n;
}
#endif

void ULog_SetPidHandler(ULogPidHandler handler)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    s_pid_handler=handler;
#else
    (void)handler;
#endif
}

uint8_t ULog_TakePidTestRequest(ULogPidTestRequest *request)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    if (!request || !s_pid_test_pending) return 0u;
    *request = s_pid_test_request;
    s_pid_test_pending = 0u;
    return 1u;
#else
    (void)request;
    return 0u;
#endif
}

void ULog_ReplyPidTest(uint32_t id, const char *status, uint8_t state,
                       uint8_t reason, uint8_t action)
{
    ULog_ReplyPidTestSession(id,status,state,reason,action,0U,0U);
}

void ULog_ReplyPidTestSession(uint32_t id, const char *status, uint8_t state,
                              uint8_t reason, uint8_t action,
                              uint16_t session, uint32_t started_ms)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    int n;
    if (!status) status = "ERROR";
    /* Keep the reply until it is accepted by the UART queue.  A direct
     * best-effort write loses RESET/STARTED replies whenever the ordinary
     * logger has temporarily filled the 230400-baud queue. */
    if (s_pid_test_reply_len) return;
    if (session) n = snprintf(s_pid_test_reply, sizeof(s_pid_test_reply),
                 "#BTLOG,PID_TEST,%lu,%s,%u,%u,%u,%u,%lu\r\n",
                 (unsigned long)id,status,(unsigned)state,(unsigned)reason,
                 (unsigned)action,(unsigned)session,(unsigned long)started_ms);
    else n = snprintf(s_pid_test_reply, sizeof(s_pid_test_reply), "#BTLOG,PID_TEST,%lu,%s,%u,%u,%u\r\n",
                 (unsigned long)id, status, (unsigned)state,
                 (unsigned)reason, (unsigned)action);
    if (n > 0 && (size_t)n < sizeof(s_pid_test_reply)) s_pid_test_reply_len=(uint16_t)n;
#else
    (void)id; (void)status; (void)state; (void)reason; (void)action;
    (void)session; (void)started_ms;
#endif
}

UART_HandleTypeDef *ULog_GetHandle(void)
{
    return &s_huart2;
}

void ULog_SetAppSnapshot(const ULogAppSnapshot *snapshot)
{
    if (snapshot != 0) s_app_snapshot = *snapshot;
}

static uint8_t ulog_try_write(const uint8_t *data, uint16_t len, uint16_t reserve)
{
#if !defined(ULOG_TEST)
    uint32_t irq_state;
#endif
#if !defined(ULOG_TEST) || defined(ULOG_ASYNC_TEST)
    uint16_t head, tail, used, free_space, first;
#endif
    /* Low-level queue also serves explicit parameter replies after log END.
     * Every ordinary logger producer still checks s_stream_enabled. */
    if (!s_inited || s_tx_failed || !data || !len) return 0u;
#if defined(ULOG_TEST) && !defined(ULOG_ASYNC_TEST)
    (void)reserve;
    if (HAL_UART_Transmit(&s_huart2, (uint8_t *)data, len, 30u) != HAL_OK) {
        g_ulog_tx_error_count++;
        s_tx_failed = 1u;
        s_stream_enabled = 0u;
        return 0u;
    }
    return 1u;
#else
    if (len >= ULOG_TX_QUEUE_SIZE) return 0u;
    /* Sole producer is main-loop; UART IRQ only consumes published head.
     * Copy with interrupts enabled, publish after bytes are ready. */
    head = s_tx_head; tail = s_tx_tail;
    used = (uint16_t)((head >= tail) ? (uint16_t)(head-tail) : (uint16_t)(ULOG_TX_QUEUE_SIZE-tail+head));
    free_space = (uint16_t)(ULOG_TX_QUEUE_SIZE - used - 1u);
    if ((uint32_t)len + reserve > free_space) return 0u;
    first = (uint16_t)(ULOG_TX_QUEUE_SIZE - head);
    if (first > len) first = len;
    memcpy(&s_tx_queue[head], data, first);
    if (len > first) memcpy(s_tx_queue, data + first, len - first);
    __DMB();
    ULOG_CRITICAL_ENTER();
    s_tx_head = (uint16_t)((head + len) % ULOG_TX_QUEUE_SIZE);
    ULOG_CRITICAL_EXIT();
    if (!s_tx_busy) ULog_TxCpltCallback();
    return 1u;
#endif
}

#if (ULOG_PID_BURST_ENABLE != 0)
#if !defined(ULOG_TEST) || defined(ULOG_ASYNC_TEST)
/* A HAL_BUSY result is transient: keep the published queue head/tail intact
 * and let the next bounded main-loop poll retry the transfer. */
static void ulog_tx_kick(void)
{
    if (s_inited && !s_tx_failed && !s_tx_busy && s_tx_tail != s_tx_head)
        ULog_TxCpltCallback();
}
#else
static void ulog_tx_kick(void) {}
#endif
#endif

void ULog_WriteRaw(const uint8_t *data, uint16_t len)
{
    if (s_stream_enabled && data && len && !ulog_try_write(data, len, 0u) && !s_tx_failed)
        g_ulog_tx_error_count++;
}

void ULog_TxCpltCallback(void)
{
    uint16_t tail, head, count;
#if !defined(ULOG_TEST)
    uint32_t irq_state;
#endif
    HAL_StatusTypeDef rc;
    if (s_inited == 0u) return;
    ULOG_CRITICAL_ENTER();
    tail = s_tx_tail;
    head = s_tx_head;
    if (s_tx_busy != 0u) {
        s_tx_tail = (uint16_t)((tail + s_tx_inflight) % ULOG_TX_QUEUE_SIZE);
        tail = s_tx_tail;
        s_tx_inflight = 0u;
    }
    s_tx_busy = 0u;
    head = s_tx_head;
    if (tail == head) {
        ULOG_CRITICAL_EXIT();
        return;
    }
    count = (head > tail) ? (uint16_t)(head - tail) :
            (uint16_t)(ULOG_TX_QUEUE_SIZE - tail);
    s_tx_inflight = count;
    s_tx_busy = 1u;
    ULOG_CRITICAL_EXIT();
#if defined(ULOG_TEST) && !defined(ULOG_ASYNC_TEST)
    (void)rc;
#else
    rc = HAL_UART_Transmit_IT(&s_huart2, &s_tx_queue[tail], count);
    if (rc != HAL_OK) {
        ULOG_CRITICAL_ENTER();
        s_tx_busy = 0u;
        s_tx_inflight = 0u;
        ULOG_CRITICAL_EXIT();
        /* HAL_BUSY means the peripheral is still finishing another transfer;
         * dropping this span loses PID_ARMED/RESET replies.  Leave s_tx_tail
         * untouched so ulog_tx_kick() can retry it. */
        if (rc == HAL_ERROR) {
            s_tx_failed = 1u;
            s_stream_enabled = 0u;
            g_ulog_tx_error_count++;
        }
    }
#endif
}

void ULog_Stop(void)
{
    if (!s_stream_enabled) return;
#if (ULOG_PID_BURST_ENABLE != 0)
    if (!s_tx_failed && (s_pid_active ||
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
                         s_pid_pending
#else
                         0u
#endif
                         )) {
        ULog_PidBurstStop();
        s_stop_requested = 1u;
        return; /* defer END until capture is frozen and queued replies finish */
    }
#endif
    if (s_data_sent && !s_tx_failed && !s_end_sent) {
        static const uint8_t end_frame[] = "#BTLOG,END\r\n";
        if (!ulog_try_write(end_frame, sizeof(end_frame)-1u, 0u)) {
            s_stop_requested = 1u;
            return;
        }
        s_end_sent = 1u;
    }
    s_stream_enabled = 0u;
    s_stop_requested = 0u;
}

uint8_t ULog_PidBurstStart(void)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    if (!ULog_IsRecording() || !s_pid_parked || s_pid_active || s_pid_pending ||
        (uint32_t)(HAL_GetTick()-s_init_ms) < ULOG_STARTUP_WAIT_MS) {
        return 0u;
    }
    s_pid_count = 0u; s_pid_upload_index = 0u; s_pid_write_index = 0u;
    s_pid_overwritten = 0u;
    s_pid_sequence = 0u; s_pid_rt_sequence = 0u; s_pid_div = 0u;
    s_pid_voltage_latest.ms = 0u;
    s_pid_voltage_latest.driver_cv = 0;
    s_pid_voltage_latest.board_cv = 0;
    s_pid_voltage_latest.sequence = 0u;
    s_pid_voltage_sent_sequence = 0u;
    s_pid_iout_latest.ms = 0u;
    for (unsigned i=0u;i<4u;++i) s_pid_iout_latest.value[i]=0;
    s_pid_iout_latest.sequence = 0u;
    s_pid_iout_sent_sequence = 0u;
    g_ulog_pid_burst_overrun = 0u; g_ulog_pid_realtime_dropped = 0u;
    g_ulog_pid_quantized_clipped = 0u;
    s_pid_fault_reported = 0u; s_pid_upload_started = 0u;
    /* Queue pressure from the normal 43-column stream must not make a valid
     * start request disappear.  The handshake is retried from the bounded
     * main-loop poll after the live channel has been published. */
    s_pid_arm_pending = 1u;
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
    s_pid_pending = 1u;
#else
    s_pid_pending = 0u;
#endif
    s_data_sent = 1u;
    s_param_snapshot_axis=s_pid_handler?0u:7u;
    s_pid_active = 1u; /* publish last */
    return 1u;
#else
    return 0u;
#endif
}

void ULog_PidBurstStop(void)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    s_pid_active = 0u;
    s_pid_arm_pending = 0u;
#if (ULOG_PID_PARKED_UPLOAD_ENABLE == 0)
    s_pid_pending = 0u;
    s_pid_upload_started = 0u;
#endif
#endif
}

uint8_t ULog_PidBurstActive(void)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    return s_pid_active;
#else
    return 0u;
#endif
}

void ULog_PidBurstSetParked(uint8_t parked)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    s_pid_parked = parked;
#else
    (void)parked;
#endif
}

#if (ULOG_PID_BURST_ENABLE != 0)
static int16_t pid_quantize(float value)
{
    if (!isfinite(value)) { g_ulog_pid_quantized_clipped++; return 0; }
    if (value > 3276.7f) { g_ulog_pid_quantized_clipped++; return 32767; }
    if (value < -3276.8f) { g_ulog_pid_quantized_clipped++; return (-32767-1); }
    return (int16_t)(value*10.0f + ((value < 0.0f) ? -0.5f : 0.5f));
}
#endif

void ULog_PidBurstSampleIsr(const ULogPidSample *sample)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    PidPacked p;
    if (!sample || !s_pid_active) return;
    ++s_pid_div;
    if (s_pid_div != 5u && s_pid_div != 10u) return;
    p.ms = sample->timestamp_ms;
    p.value[0] = pid_quantize(sample->fl_target);
    p.value[1] = pid_quantize(sample->fl_actual);
    p.value[2] = pid_quantize(sample->fl_output);
    p.value[3] = pid_quantize(sample->fr_target);
    p.value[4] = pid_quantize(sample->fr_actual);
    p.value[5] = pid_quantize(sample->fr_output);
    p.value[6] = pid_quantize(sample->rl_target);
    p.value[7] = pid_quantize(sample->rl_actual);
    p.value[8] = pid_quantize(sample->rl_output);
    p.value[9] = pid_quantize(sample->rr_target);
    p.value[10] = pid_quantize(sample->rr_actual);
    p.value[11] = pid_quantize(sample->rr_output);
    /* Voltage is kept separately from the 28-byte rolling wheel record so
     * the existing 56 KB cache and 36-byte PID wire frame stay compatible. */
    if (isfinite(sample->driver_voltage) && isfinite(sample->board_voltage)) {
        float dv = sample->driver_voltage * 100.0f;
        float bv = sample->board_voltage * 100.0f;
        if (dv > 32767.0f) dv = 32767.0f;
        if (dv < -32768.0f) dv = -32768.0f;
        if (bv > 32767.0f) bv = 32767.0f;
        if (bv < -32768.0f) bv = -32768.0f;
        s_pid_voltage_latest.ms = p.ms;
        s_pid_voltage_latest.driver_cv = (int16_t)(dv >= 0.0f ? dv + 0.5f : dv - 0.5f);
        s_pid_voltage_latest.board_cv = (int16_t)(bv >= 0.0f ? bv + 0.5f : bv - 0.5f);
        s_pid_voltage_latest.sequence = s_pid_sequence;
    }
    s_pid_iout_latest.ms = p.ms;
    s_pid_iout_latest.value[0] = pid_quantize(sample->fl_i_out);
    s_pid_iout_latest.value[1] = pid_quantize(sample->fr_i_out);
    s_pid_iout_latest.value[2] = pid_quantize(sample->rl_i_out);
    s_pid_iout_latest.value[3] = pid_quantize(sample->rr_i_out);
    s_pid_iout_latest.sequence = s_pid_sequence;
    s_pid_latest = p;
    s_pid_sequence++;
    if (s_pid_div == 10u) {
        s_pid_div = 0u;
        /* Cache capacity limits history, never the live stream. Freeze only
         * on explicit STOP or overall log termination. */
        s_pid_records[s_pid_write_index] = p;
        if (++s_pid_write_index >= ULOG_PID_BURST_CAPACITY) s_pid_write_index = 0u;
        if (s_pid_count < ULOG_PID_BURST_CAPACITY) s_pid_count++;
        else s_pid_overwritten++;
    }
#else
    (void)sample;
#endif
}

#if (ULOG_PID_BURST_ENABLE != 0)
static uint16_t pid_crc(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xffffu, i;
    uint8_t bit;
    for (i=0u; i<len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (bit=0u; bit<8u; ++bit)
            crc = (uint16_t)((crc & 0x8000u) ? ((uint32_t)crc<<1)^0x1021u : (uint32_t)crc<<1);
    }
    return crc;
}

/* 36-byte LE frame: A5 5A 01 kind, seq:u16, ms:u32,
 * 12*i16 (scale=0.1), CRC16-CCITT (bytes 2..33):u16.
 * kind 1=live, 2=stored; ASCII ULog43 lines remain unchanged. */
static uint8_t pid_send(const PidPacked *p, uint8_t kind, uint16_t seq)
{
    uint8_t f[36], i;
    uint16_t crc, v;
    f[0]=0xa5u; f[1]=0x5au; f[2]=1u; f[3]=kind;
    f[4]=(uint8_t)seq; f[5]=(uint8_t)(seq>>8);
    for (i=0u; i<4u; ++i) f[6u+i]=(uint8_t)(p->ms>>(8u*i));
    for (i=0u; i<12u; ++i) {
        v=(uint16_t)p->value[i];
        f[10u+2u*i]=(uint8_t)v; f[11u+2u*i]=(uint8_t)(v>>8);
    }
    crc=pid_crc(f+2,32u); f[34]=(uint8_t)crc; f[35]=(uint8_t)(crc>>8);
    return ulog_try_write(f,sizeof(f),1024u); /* reserve room for ULog43 */
}

/* 16-byte LE voltage frame: A5 5A 01 kind=3, seq:u16, ms:u32,
 * driver/board centivolts:i16, CRC16-CCITT (bytes 2..13):u16. */
static uint8_t pid_send_voltage(const PidVoltageLatest *v)
{
    uint8_t f[16]; uint16_t crc;
    f[0]=0xa5u; f[1]=0x5au; f[2]=1u; f[3]=3u;
    f[4]=(uint8_t)v->sequence; f[5]=(uint8_t)(v->sequence>>8);
    f[6]=(uint8_t)v->ms; f[7]=(uint8_t)(v->ms>>8);
    f[8]=(uint8_t)(v->ms>>16); f[9]=(uint8_t)(v->ms>>24);
    f[10]=(uint8_t)v->driver_cv; f[11]=(uint8_t)(v->driver_cv>>8);
    f[12]=(uint8_t)v->board_cv; f[13]=(uint8_t)(v->board_cv>>8);
    crc=pid_crc(f+2,12u); f[14]=(uint8_t)crc; f[15]=(uint8_t)(crc>>8);
    return ulog_try_write(f,sizeof(f),1024u);
}

/* 20-byte LE I-term frame: kind=4, four PWM I-term outputs at scale 0.1. */
static uint8_t pid_send_iout(const PidIoutLatest *v)
{
    uint8_t f[20]; uint16_t crc; unsigned i;
    f[0]=0xa5u; f[1]=0x5au; f[2]=1u; f[3]=4u;
    f[4]=(uint8_t)v->sequence; f[5]=(uint8_t)(v->sequence>>8);
    f[6]=(uint8_t)v->ms; f[7]=(uint8_t)(v->ms>>8);
    f[8]=(uint8_t)(v->ms>>16); f[9]=(uint8_t)(v->ms>>24);
    for(i=0u;i<4u;++i){uint16_t x=(uint16_t)v->value[i];f[10u+2u*i]=(uint8_t)x;f[11u+2u*i]=(uint8_t)(x>>8);}
    crc=pid_crc(f+2,16u);f[18]=(uint8_t)crc;f[19]=(uint8_t)(crc>>8);
    return ulog_try_write(f,sizeof(f),1024u);
}

static const char *const s_param_axes[7]={"FL","FR","RL","RR","X","Y","TH"};

static void pid_param_reply(const ULogPidRequest *r, const char *kind)
{
    ULogPidValues v={0};
    const char *reason;
    int n;
    if (r->write && (s_pid_active || s_pid_pending)) reason="CAPTURE_BUSY";
    else reason=s_pid_handler?s_pid_handler(r,&v):"UNSUPPORTED";
    if (strcmp(reason,"OK"))
        n=snprintf(s_param_reply,sizeof(s_param_reply),"#BTLOG,PID_ERROR,%lu,%s\r\n",
                   (unsigned long)r->id,reason);
    else {
        if (s_pid_active || s_pid_pending) v.editable=0u;
        n=snprintf(s_param_reply,sizeof(s_param_reply),
            "#BTLOG,%s,%lu,%lu,%s,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u\r\n",
            kind,(unsigned long)r->id,(unsigned long)v.revision,s_param_axes[r->axis],
            r->write?"SET":"READ",v.kp,v.ki,v.kd,v.integral_max,v.output_max,
            v.period_ms,v.ff_gain,v.deadzone,v.ff_min_speed,v.ramp,v.slew,v.lpf,
            v.kick_step,v.kick_max,v.stuck_ratio,(unsigned)v.editable);
    }
    s_param_reply_len=(n>0 && (size_t)n<sizeof(s_param_reply))?(uint16_t)n:0u;
}

static uint8_t pid_parse_u32(const char *s, uint32_t *v)
{
    char *end; unsigned long x;
    if (!s || !*s || *s<'0' || *s>'9') return 0u;
    errno=0; x=strtoul(s,&end,10);
    if (errno || *end || x>UINT32_MAX) return 0u;
    *v=(uint32_t)x; return 1u;
}

static void pid_param_command(void)
{
    char *tokens[11], *p; unsigned n=0u,i; ULogPidRequest r={0};
    for (p=strtok(s_rx_line," ");p && n<11u;p=strtok(0," ")) tokens[n++]=p;
    if (n>=3u) (void)pid_parse_u32(tokens[2],&r.id);
    if (p || (n!=4u && n!=8u && n!=10u) || strcmp(tokens[0],"@PID") ||
        !pid_parse_u32(tokens[2],&r.id) || !r.id) goto malformed;
    if (n==4u && !strcmp(tokens[1],"GET")) {
        for (i=0u;i<7u && strcmp(tokens[3],s_param_axes[i]);++i) {}
    } else if (n==8u && !strcmp(tokens[1],"SET")) {
        r.write=1u;
        if (!pid_parse_u32(tokens[3],&r.revision)) goto malformed;
        for (i=0u;i<7u && strcmp(tokens[4],s_param_axes[i]);++i) {}
        for (unsigned j=0u;j<3u;++j) {
            char *end; float value;
            errno=0; value=strtof(tokens[5u+j],&end);
            if (errno || end==tokens[5u+j] || *end || !isfinite(value)) goto malformed;
            if (j==0u) r.kp=value; else if (j==1u) r.ki=value; else r.kd=value;
        }
    } else if (n==10u && !strcmp(tokens[1],"CONFIG")) {
        r.write=2u;
        if (!pid_parse_u32(tokens[3],&r.revision)) goto malformed;
        for (i=0u;i<7u && strcmp(tokens[4],s_param_axes[i]);++i) {}
        for (unsigned j=0u;j<5u;++j) {
            char *end; float value;
            errno=0; value=strtof(tokens[5u+j],&end);
            if (errno || end==tokens[5u+j] || *end || !isfinite(value)) goto malformed;
            if (j==0u) r.period_ms=value; else if (j==1u) r.integral_max=value;
            else if (j==2u) r.output_max=value; else if (j==3u) r.deadzone=value;
            else r.ff_gain=value;
        }
    } else goto malformed;
    if (i>=7u) goto malformed;
    r.axis=(uint8_t)i; pid_param_reply(&r,"PID_PARAM");return;
malformed:
    {
        int len=snprintf(s_param_reply,sizeof(s_param_reply),
                         "#BTLOG,PID_ERROR,%lu,MALFORMED\r\n",(unsigned long)r.id);
        s_param_reply_len=(len>0 && (size_t)len<sizeof(s_param_reply))?(uint16_t)len:0u;
    }
}

static void pid_commands(void)
{
    char ch; uint8_t budget=32u;
    if (s_rx_overflow) {s_rx_bad=1u;s_rx_overflow=0u;}
    /* Backpressure retains the already-executed response; never repeat SET. */
    if (s_param_reply_len) {
        if (ulog_try_write((uint8_t *)s_param_reply,s_param_reply_len,0u)) s_param_reply_len=0u;
        else return;
    }
    if (s_pid_test_reply_len) {
        if (ulog_try_write((uint8_t *)s_pid_test_reply,s_pid_test_reply_len,0u)) s_pid_test_reply_len=0u;
        else return;
    }
#if (ULOG_PID_BURST_ENABLE != 0)
    if (s_pid_line_reply_len) {
        if (ulog_try_write((uint8_t *)s_pid_line_reply,s_pid_line_reply_len,0u)) s_pid_line_reply_len=0u;
        else return;
    }
#endif
    while (s_rx_tail != s_rx_head && budget--) {
        ch=(char)s_rx_queue[s_rx_tail];s_rx_tail=(uint8_t)((s_rx_tail+1u)&127u);
        if (ch=='\r') continue;
        if (ch=='\n') {
            s_rx_line[s_rx_len]=0;
            if (!s_rx_bad) {
                if (!strcmp(s_rx_line,"@PID START")) {
                    uint8_t was_active=s_pid_active;
                    if (!ULog_PidBurstStart()) {
                        if (was_active) ulog_queue_pid_rejection("active");
                        else if (s_pid_pending) ulog_queue_pid_rejection("busy");
                        else if (!ULog_IsRecording()) ulog_queue_pid_rejection("not_recording");
                        else if (!s_pid_parked) ulog_queue_pid_rejection("not_parked");
                        else if ((uint32_t)(HAL_GetTick()-s_init_ms) < ULOG_STARTUP_WAIT_MS)
                            ulog_queue_pid_rejection("warmup");
                        else ulog_queue_pid_rejection("busy");
                    }
                } else if (!strcmp(s_rx_line,"@PID STOP")) ULog_PidBurstStop();
                else if (!strncmp(s_rx_line,"@PID TEST",9u) ||
                         !strncmp(s_rx_line,"@PID ROUTE",10u)) {
                    char *tokens[8], *p; unsigned n=0u; uint32_t id=0u, action=0u;
                    uint32_t speed_cmps=0u, direction=0u, duration_ms=8000u, distance_cm=0u;
                    for (p=strtok(s_rx_line," ");p && n<8u;p=strtok(0," ")) tokens[n++]=p;
                    if ((n>=5u && n<=6u && !strcmp(tokens[1],"TESTCFG")) ||
                        (n==7u && !strcmp(tokens[1],"ROUTECFG")) ||
                        (n==4u && !strcmp(tokens[1],"TEST")) ||
                        (n==3u && (!strcmp(tokens[1],"TEST_STOP") ||
                                   !strcmp(tokens[1],"TEST_RESET") ||
                                   !strcmp(tokens[1],"TEST_STATUS")))) {
                        if (!pid_parse_u32(tokens[2],&id) || !id ||
                            ((n==4u && !pid_parse_u32(tokens[3],&action)) || action > 255u) ||
                            ((n>=5u && n<=6u && !strcmp(tokens[1],"TESTCFG") && (!pid_parse_u32(tokens[3],&speed_cmps) ||
                                        !pid_parse_u32(tokens[4],&direction) ||
                                        (n==6u && !pid_parse_u32(tokens[5],&duration_ms)) ||
                                        speed_cmps < 1u || speed_cmps > 200u || direction > 9u ||
                                        duration_ms < 100u || duration_ms > 600000u)) ||
                            (n==7u && !strcmp(tokens[1],"ROUTECFG") &&
                             (!pid_parse_u32(tokens[3],&speed_cmps) ||
                              !pid_parse_u32(tokens[4],&direction) ||
                              !pid_parse_u32(tokens[5],&distance_cm) ||
                              !pid_parse_u32(tokens[6],&duration_ms) ||
                              speed_cmps < 1u || speed_cmps > 200u ||
                              (direction > 3u && direction < 6u) || direction > 9u ||
                              distance_cm < 1u || distance_cm > 1000u ||
                              duration_ms < 100u || duration_ms > 600000u)))) {
                            ULog_ReplyPidTest(id,"MALFORMED",0u,0u,0u);
                        }
#if APP_PID_TEST_ENABLE
                        else if (s_pid_test_pending) {
                            ULog_ReplyPidTest(id,"BUSY",0u,0u,0u);
                        } else {
                            s_pid_test_request.id=id;
                            s_pid_test_request.action=(uint8_t)action;
                            s_pid_test_request.slow_speed_cmps=(uint16_t)speed_cmps;
                            s_pid_test_request.slow_direction=(uint8_t)direction;
                            s_pid_test_request.slow_duration_ms=duration_ms;
                            s_pid_test_request.route_distance_cm=(uint16_t)distance_cm;
                            s_pid_test_request.command = (n==7u && !strcmp(tokens[1],"ROUTECFG")) ? ULOG_PID_TEST_ROUTE_CONFIG :
                                n>=5u ? ULOG_PID_TEST_CONFIG :
                                n==4u ? ULOG_PID_TEST_RUN :
                                (!strcmp(tokens[1],"TEST_STOP") ? ULOG_PID_TEST_STOP :
                                 (!strcmp(tokens[1],"TEST_RESET") ? ULOG_PID_TEST_RESET : ULOG_PID_TEST_STATUS));
                            s_pid_test_pending=1u;
                        }
#else
                        else {
                            ULog_ReplyPidTest(id,"UNSUPPORTED",0u,0u,0u);
                        }
#endif
                    } else {
                        ULog_ReplyPidTest(id,"MALFORMED",0u,0u,0u);
                    }
                }
                else if (!strncmp(s_rx_line,"@PID PICK",9u)) {
                    char *tokens[7], *p; unsigned n=0u;
                    uint32_t id=0u,slot=0u,reverse=0u,clockwise=0u;
                    for (p=strtok(s_rx_line," ");p && n<7u;p=strtok(0," ")) tokens[n++]=p;
                    if (n!=6u || p || strcmp(tokens[1],"PICKCFG") ||
                        !pid_parse_u32(tokens[2],&id) || !id ||
                        !pid_parse_u32(tokens[3],&slot) || slot<1u || slot>3u ||
                        !pid_parse_u32(tokens[4],&reverse) || reverse>1u ||
                        !pid_parse_u32(tokens[5],&clockwise) || clockwise>1u)
                        ULog_ReplyPidTest(id,"MALFORMED",0u,0u,10u);
#if APP_PID_TEST_ENABLE
                    else if (s_pid_test_pending) ULog_ReplyPidTest(id,"BUSY",0u,0u,10u);
                    else {
                        memset(&s_pid_test_request,0,sizeof(s_pid_test_request));
                        s_pid_test_request.id=id;
                        s_pid_test_request.command=ULOG_PID_TEST_PICK_CONFIG;
                        s_pid_test_request.pick_slot=(uint8_t)slot;
                        s_pid_test_request.pick_reverse=(uint8_t)reverse;
                        s_pid_test_request.pick_clockwise=(uint8_t)clockwise;
                        s_pid_test_pending=1u;
                    }
#else
                    else ULog_ReplyPidTest(id,"UNSUPPORTED",0u,0u,10u);
#endif
                }
                else if (!strncmp(s_rx_line,"@PID RING",9u) || !strncmp(s_rx_line,"@PID MAT",8u)) {
                    char *tokens[10], *p; unsigned n=0u, i;
                    uint32_t id=0u, a[6]={0u}; float matrix[4]={0}; uint8_t valid=1u, cal, material;
                    for (p=strtok(s_rx_line," ");p && n<10u;p=strtok(0," ")) tokens[n++]=p;
                    material=(uint8_t)(n>1u && !strncmp(tokens[1],"MAT",3u));
                    cal=(uint8_t)(n>1u && !strcmp(tokens[1],material ? "MATCAL" : "RINGCAL"));
                    if (n<3u || !pid_parse_u32(tokens[2],&id) || !id || p ||
                        (cal ? n!=7u : (n!=9u || strcmp(tokens[1],material ? "MATCFG" : "RINGCFG")))) valid=0u;
                    if (valid && cal) {
                        for (i=0u;i<4u;++i) {
                            char *end; errno=0; matrix[i]=strtof(tokens[i+3u],&end);
                            if (errno || *end || end==tokens[i+3u] || !isfinite(matrix[i]) ||
                                fabsf(matrix[i])>100000.0f) valid=0u;
                        }
                    } else if (valid) {
                        for (i=0u;i<6u;++i) if (!pid_parse_u32(tokens[i+3u],&a[i])) valid=0u;
                        if (a[0]<1u || a[0]>(material ? 6u : 3u) || a[1]>2u || a[2]<1u || a[2]>12u ||
                            a[3]<1u || a[3]>50u || a[4]<1u || a[4]>30u ||
                            a[5]<1000u || a[5]>35000u) valid=0u;
                    }
                    if (!valid) ULog_ReplyPidTest(id,"MALFORMED",0u,0u,9u);
#if APP_PID_TEST_ENABLE
                    else if (s_pid_test_pending) ULog_ReplyPidTest(id,"BUSY",0u,0u,9u);
                    else {
                        memset(&s_pid_test_request,0,sizeof(s_pid_test_request));
                        s_pid_test_request.id=id;
                        s_pid_test_request.command=material ?
                            (cal ? ULOG_PID_TEST_MATERIAL_CAL : ULOG_PID_TEST_MATERIAL_CONFIG) :
                            (cal ? ULOG_PID_TEST_RING_CAL : ULOG_PID_TEST_RING_CONFIG);
                        s_pid_test_request.ring_target=(uint8_t)a[0];
                        s_pid_test_request.ring_mode=(uint8_t)a[1];
                        s_pid_test_request.slow_speed_cmps=(uint16_t)a[2];
                        s_pid_test_request.ring_step_mm=(uint16_t)a[3];
                        s_pid_test_request.ring_tolerance_px=(uint16_t)a[4];
                        s_pid_test_request.slow_duration_ms=a[5];
                        memcpy(s_pid_test_request.ring_matrix,matrix,sizeof(matrix));
                        s_pid_test_pending=1u;
                    }
#else
                    else ULog_ReplyPidTest(id,"UNSUPPORTED",0u,0u,9u);
#endif
                }
                else if (!strncmp(s_rx_line,"@PID ",5u)) pid_param_command();
            }
            s_rx_len=0u;s_rx_bad=0u;
            break; /* At most one complete command per main-loop poll. */
        } else if (s_rx_len < sizeof(s_rx_line)-1u) s_rx_line[s_rx_len++]=ch;
        else s_rx_bad=1u;
    }
    if (s_param_reply_len && ulog_try_write((uint8_t *)s_param_reply,s_param_reply_len,0u))
        s_param_reply_len=0u;
    if (s_pid_test_reply_len && ulog_try_write((uint8_t *)s_pid_test_reply,s_pid_test_reply_len,0u))
        s_pid_test_reply_len=0u;
    if (s_pid_line_reply_len && ulog_try_write((uint8_t *)s_pid_line_reply,s_pid_line_reply_len,0u))
        s_pid_line_reply_len=0u;
}
#ifdef ULOG_TEST
void ULog_TestRx(const char *text)
{
    while (*text) {
        uint8_t next=(uint8_t)((s_rx_head+1u)&127u);
        if (next==s_rx_tail) {s_rx_overflow=1u;break;}
        s_rx_queue[s_rx_head]=(uint8_t)*text++;s_rx_head=next;
    }
}
#endif
#endif

void ULog_RxCpltCallback(void)
{
#if (ULOG_PID_BURST_ENABLE != 0) && !defined(ULOG_TEST)
    uint8_t next=(uint8_t)((s_rx_head+1u)&127u);
    if (next != s_rx_tail) { s_rx_queue[s_rx_head]=s_rx_byte; s_rx_head=next; }
    else s_rx_overflow=1u;
    if (HAL_UART_Receive_IT(&s_huart2,&s_rx_byte,1u) != HAL_OK) s_rx_overflow=1u;
#endif
}

void ULog_ErrorCallback(void)
{
#if (ULOG_PID_BURST_ENABLE != 0) && !defined(ULOG_TEST)
    __HAL_UART_CLEAR_OREFLAG(&s_huart2);
    if (s_huart2.RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(&s_huart2,&s_rx_byte,1u);
    s_rx_overflow=1u;
#endif
}

void ULog_PidBurstPoll(void)
{
#if (ULOG_PID_BURST_ENABLE != 0)
    PidPacked p;
    PidVoltageLatest voltage;
    uint16_t seq;
#if !defined(ULOG_TEST)
    uint32_t irq_state;
#endif
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
    uint32_t now=HAL_GetTick();
#endif
    if (!s_inited || s_tx_failed) return;
    /* Retry a transfer that previously returned HAL_BUSY without producing a
     * second copy or dropping the pending queue span. */
    ulog_tx_kick();
    pid_commands(); /* Remains available after END; does not rearm recording. */
    if (!s_stream_enabled) return;
    if (s_pid_arm_pending) {
        static const uint8_t armed[]="#BTLOG,PID_ARMED,storage_hz=100,realtime_hz=200,capacity=2000,cache=rolling\r\n";
        if (ulog_try_write(armed, sizeof(armed)-1u, 0u)) s_pid_arm_pending = 0u;
    }
    if (s_param_snapshot_axis<7u && !s_param_reply_len) {
        ULogPidRequest request={0};request.axis=s_param_snapshot_axis++;
        pid_param_reply(&request,"PID_USED");
    }
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
    uint8_t upload_ready;
    /* Optional final upload cannot arm a capture or bypass the ordinary
     * parked gate while recording is still running. */
    upload_ready = s_pid_parked ||
                   (s_stop_requested && s_app_snapshot.finished &&
                    s_app_snapshot.terminal_outputs_stopped);
    if (!upload_ready) s_pid_was_parked=0u;
    else if (!s_pid_was_parked) { s_pid_was_parked=1u; s_pid_parked_since=now; }
#endif
    if (s_pid_active ||
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
        s_pid_pending
#else
        0u
#endif
        ) {
        ULOG_CRITICAL_ENTER();
        p=s_pid_latest; seq=s_pid_sequence;
        ULOG_CRITICAL_EXIT();
        if (seq != s_pid_rt_sequence) {
            if ((uint16_t)(seq-s_pid_rt_sequence)>1u)
                g_ulog_pid_realtime_dropped+=(uint16_t)(seq-s_pid_rt_sequence-1u);
            s_pid_rt_sequence=seq;
            if (!pid_send(&p,1u,seq)) g_ulog_pid_realtime_dropped++;
        }
        /* ADC is filtered at 10 Hz. Send that fresh value at most 10 Hz,
         * timestamped with the corresponding PID sample; no interpolation. */
        ULOG_CRITICAL_ENTER();
        voltage = s_pid_voltage_latest;
        ULOG_CRITICAL_EXIT();
        if (voltage.sequence != 0u && voltage.sequence != s_pid_voltage_sent_sequence &&
            (uint16_t)(voltage.sequence - s_pid_voltage_sent_sequence) >= 20u) {
            if (pid_send_voltage(&voltage)) s_pid_voltage_sent_sequence = voltage.sequence;
        }
        ULOG_CRITICAL_ENTER();
        PidIoutLatest iout = s_pid_iout_latest;
        ULOG_CRITICAL_EXIT();
        if (iout.sequence != 0u && iout.sequence != s_pid_iout_sent_sequence && pid_send_iout(&iout))
            s_pid_iout_sent_sequence = iout.sequence;
    }
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
    if (!s_pid_active && s_pid_pending && upload_ready && s_pid_was_parked &&
               (uint32_t)(now-s_pid_parked_since)>=500u) {
        if (!s_pid_upload_started) {
            static const uint8_t begin[]="#BTLOG,PID_BEGIN,timestamp_ms,fl_target,fl_actual,fl_output,fr_target,fr_actual,fr_output,rl_target,rl_actual,rl_output,rr_target,rr_actual,rr_output\r\n";
            if (ulog_try_write(begin,sizeof(begin)-1u,1024u)) s_pid_upload_started=1u;
        } else if (s_pid_upload_index < s_pid_count) {
            uint16_t index=s_pid_upload_index;
            /* Once full, write_index points to the oldest retained sample. */
            if (s_pid_count == ULOG_PID_BURST_CAPACITY) {
                index=(uint16_t)(index+s_pid_write_index);
                if (index >= ULOG_PID_BURST_CAPACITY) index-=ULOG_PID_BURST_CAPACITY;
            }
            p=s_pid_records[index];
            if (pid_send(&p,2u,s_pid_upload_index)) s_pid_upload_index++;
        } else if (!s_pid_fault_reported) {
            static char status[160];
            int n=snprintf(status,sizeof(status),
                "#BTLOG,PID_STATS,count=%u,live_drop=%lu,clipped=%lu,overrun=%lu,overwritten=%lu\r\n",
                (unsigned)s_pid_count,(unsigned long)g_ulog_pid_realtime_dropped,
                (unsigned long)g_ulog_pid_quantized_clipped,
                (unsigned long)g_ulog_pid_burst_overrun,(unsigned long)s_pid_overwritten);
            if (n>0 && (size_t)n<sizeof(status) &&
                ulog_try_write((const uint8_t *)status,(uint16_t)n,1024u))
                s_pid_fault_reported=1u;
        } else {
            static const uint8_t end[]="#BTLOG,PID_END\r\n";
            if (ulog_try_write(end,sizeof(end)-1u,1024u)) {
                s_pid_pending=0u; s_pid_upload_started=0u;
            }
        }
    }
#endif
#endif
    if (s_stop_requested) {
#if (ULOG_PID_BURST_ENABLE != 0)
#if (ULOG_PID_PARKED_UPLOAD_ENABLE != 0)
        if (s_pid_pending || s_param_snapshot_axis<7u || s_param_reply_len) return;
#else
        if (s_param_snapshot_axis<7u || s_param_reply_len) return;
#endif
#endif
        ULog_Stop();
    }
}

uint8_t ULog_IsRecording(void)
{
    return s_inited && s_stream_enabled && !s_stop_requested;
}

uint8_t ULog_Rearm(void)
{
    static const uint8_t end_frame[] = "#BTLOG,END\r\n";
    if (!s_inited || s_tx_failed) return 0u;
#if (ULOG_PID_BURST_ENABLE != 0)
    /* RESET also recovers an orphan capture after a late/missed PID_ARMED.
     * Stop it before opening the next diagnostic session. */
    if (s_pid_active || s_pid_arm_pending || s_pid_pending ||
        s_pid_upload_started || s_param_snapshot_axis<7u) {
        ULog_PidBurstStop();
        s_pid_arm_pending=0u;
        s_pid_pending=0u;
        s_pid_upload_started=0u;
        s_pid_upload_index=0u;
        s_pid_fault_reported=0u;
        s_param_snapshot_axis=7u;
    }
#endif
    if (s_stop_requested && !s_end_sent) {
        if (!ulog_try_write(end_frame, sizeof(end_frame)-1u, 0u)) return 0u;
        s_end_sent = 1u;
    }
    s_stream_enabled = 1u;
    s_end_sent = 0u;
    s_data_sent = 0u;
    s_stop_requested = 0u;
    s_last_ms = HAL_GetTick();
    s_odo = 0.0f;
    s_have_last = 0u;
    return ULog_IsRecording();
}

void ULog_Printf(const char *s)
{
    if (s == 0) {
        return;
    }
    ULog_WriteRaw((const uint8_t *)s, (uint16_t)strlen(s));
}

void ULog_Init(void)
{
    GPIO_InitTypeDef g = {0};
    if (s_inited != 0u) return; /* Never rearm a stopped log. */

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    g.Pin       = GPIO_PIN_5 | GPIO_PIN_6;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &g);

    s_huart2.Instance          = USART2;
    s_huart2.Init.BaudRate     = ULOG_BAUD_RATE;
    s_huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    s_huart2.Init.StopBits     = UART_STOPBITS_1;
    s_huart2.Init.Parity       = UART_PARITY_NONE;
    s_huart2.Init.Mode         = UART_MODE_TX_RX;
    s_huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    s_huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&s_huart2) != HAL_OK) {
        s_inited = 0u;
        return;
    }

#if !defined(ULOG_TEST)
    /* Logging IRQ must not preempt TIM6 priority 4 control updates. */
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
#endif

    s_inited = 1u;
    s_stream_enabled = 1u;
    s_end_sent = 0u;
    s_data_sent = 0u;
    s_tx_failed = 0u;
    s_init_ms = HAL_GetTick();
    s_last_ms = s_init_ms;
    g_ulog_tx_error_count = 0u;
    g_ulog_format_error_count = 0u;
    g_ulog_last_line_len = 0u;
    s_odo = 0.0f;
    s_have_last = 0u;
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_tx_inflight = 0u;
    s_tx_busy = 0u;
#if (ULOG_PID_BURST_ENABLE != 0)
    s_pid_count=0u; s_pid_active=0u; s_pid_pending=0u;
    s_pid_test_pending=0u;
    s_pid_test_reply_len=0u;
    s_pid_line_reply_len=0u;
#if !defined(ULOG_TEST)
    (void)HAL_UART_Receive_IT(&s_huart2,&s_rx_byte,1u);
#endif
#endif


    /* Do not send the old #U43 marker immediately at boot: the external
     * recorder may not be initialized yet. Log data starts after delay. */
}

static float ulog_wrap180(float deg)
{
    /* Bounded even for corrupt/non-finite feedback during a fault. */
    deg = fmodf(deg, 360.0f);
    if (deg > 180.0f) deg -= 360.0f;
    if (deg < -180.0f) deg += 360.0f;
    return deg;
}

static uint8_t ulog_finished(void)
{
    return s_app_snapshot.finished;
}

void ULog_Poll(const MecanumChassis_t *chassis)
{
    /* MUST be static: main stack is only 1KB; local buf[640] caused HardFault. */
    static char buf[768];
    static float ch[43];
    int n;
    uint32_t now;
    float yaw_deg, imu_deg, eyaw;
    float ex, ey, elat;
    float vx, vy, v_mps, v_act_mps;
    float yrate_dps;
    uint8_t i;
    uint8_t phase;
    uint8_t finished;

    /* Retry a queued PID frame even after the stream has been stopped. */
#if (ULOG_PID_BURST_ENABLE != 0)
    ulog_tx_kick();
#endif
    if (!ULog_IsRecording()) return;
#if (ULOG_PID_BURST_ENABLE != 0)
    /* During a PID session the 200 Hz binary stream is the diagnostic
     * channel.  Do not let the lower-priority 43-column stream starve its
     * handshake or saturate the 230400-baud link. */
    if (s_pid_active) return;
#endif
    finished = ulog_finished();
    if ((chassis == 0) ||
        (chassis->motor_lf == 0) || (chassis->motor_rf == 0) ||
        (chassis->motor_lb == 0) || (chassis->motor_rb == 0)) {
        if (finished) ULog_Stop();
        return;
    }

    now = HAL_GetTick();
    if ((uint32_t)(now - s_init_ms) < ULOG_STARTUP_WAIT_MS) {
        if (finished) ULog_Stop(); /* Recorder may not be ready yet. */
        return;
    }
    if (!finished && (uint32_t)(now - s_last_ms) < ULOG_PERIOD_MS) {
        return;
    }
    s_last_ms = now;

    if (s_have_last != 0u) {
        float dx = chassis->x_pos - s_last_x;
        float dy = chassis->y_pos - s_last_y;
        s_odo += sqrtf(dx * dx + dy * dy);
    }
    s_last_x = chassis->x_pos;
    s_last_y = chassis->y_pos;
    s_have_last = 1u;

    yaw_deg = chassis->theta_pos * (180.0f / (float)M_PI);
    imu_deg = s_app_snapshot.imu_yaw_deg;
    ex = chassis->x_target - chassis->x_pos;
    ey = chassis->y_target - chassis->y_pos;
    eyaw = ulog_wrap180(chassis->theta_target * (180.0f / (float)M_PI) - yaw_deg);

    /* body-frame lateral error */
    {
        float c = cosf(chassis->theta_pos);
        float s = sinf(chassis->theta_pos);
        elat = -ex * s + ey * c;
    }

    vx = chassis->vx_target;
    vy = chassis->vy_target;
    v_mps = sqrtf(vx * vx + vy * vy);
    yrate_dps = chassis->omega_target * (180.0f / (float)M_PI);

    v_act_mps = 0.25f * (
        fabsf(chassis->motor_lf->actual_speed) +
        fabsf(chassis->motor_rf->actual_speed) +
        fabsf(chassis->motor_lb->actual_speed) +
        fabsf(chassis->motor_rb->actual_speed)) / ULOG_PULSE_PER_METER;

    phase = s_app_snapshot.phase;

    for (i = 0; i < 43u; i++) {
        ch[i] = 0.0f;
    }

    ch[0]  = (float)chassis->mode;
    ch[1]  = (float)phase;
    ch[2]  = (float)s_app_snapshot.status;
    ch[3]  = (float)s_app_snapshot.action_index;
    ch[6]  = (float)s_app_snapshot.error;
    ch[7]  = (float)s_app_snapshot.plan_index;
    ch[9]  = (float)s_app_snapshot.plan_done;
    ch[4]  = (float)chassis->target_reached;
    ch[5]  = (float)now;                 /* ms */
    ch[8]  = (float)phase;
    ch[10] = chassis->vx_actual;        /* measured body vx, m/s */
    ch[11] = chassis->vy_actual;        /* measured body vy, m/s */
    ch[12] = chassis->vx_target;        /* target body vx, m/s */
    ch[13] = chassis->vy_target;        /* target body vy, m/s */
    if (!chassis->body_frame) {
        /* Position-loop targets are world velocities; the existing viewer
         * compares these columns with measured body velocities. */
        float c = cosf(chassis->theta_pos), s = sinf(chassis->theta_pos);
        ch[12] = chassis->vx_target * c + chassis->vy_target * s;
        ch[13] = -chassis->vx_target * s + chassis->vy_target * c;
    }
    ch[14] = chassis->omega_target;      /* st_tgt-like */
    ch[15] = chassis->omega_actual;
    ch[16] = yaw_deg;
    ch[17] = imu_deg;
    ch[18] = yrate_dps;
    ch[19] = v_mps / ULOG_PV;            /* viewer * PV => m/s */
    ch[20] = v_act_mps / ULOG_PV;
    ch[21] = chassis->x_target;
    ch[22] = chassis->y_target;
    ch[23] = chassis->theta_target * (180.0f / (float)M_PI);
    ch[24] = ex;
    ch[25] = ey;
    ch[26] = eyaw;
    ch[27] = chassis->motor_lf->target_speed;
    ch[28] = chassis->motor_lf->actual_speed;
    ch[29] = chassis->motor_rf->actual_speed;
    ch[30] = chassis->motor_lb->actual_speed;
    ch[31] = chassis->motor_rb->actual_speed;
    ch[32] = chassis->x_pos;             /* ox */
    ch[33] = chassis->y_pos;             /* oy */
    ch[34] = s_odo;                      /* odo */
    ch[35] = chassis->motor_rf->target_speed;
    ch[36] = chassis->motor_lb->target_speed;
    ch[37] = chassis->motor_rb->target_speed;
    ch[38] = fmaxf(fmaxf(fabsf(chassis->motor_lf->output),
                         fabsf(chassis->motor_rf->output)),
                   fmaxf(fabsf(chassis->motor_lb->output),
                         fabsf(chassis->motor_rb->output)));
    ch[39] = elat;
    ch[40] = Vbat_GetDriverVoltage();   /* D36A/driver VIN, V */
    ch[41] = Vbat_GetBoardVoltage();    /* board VIN, V */
    ch[42] = eyaw;                       /* herr */

    for (i = 0; i < 43u; i++) {
        if (!isfinite(ch[i])) {
            g_ulog_format_error_count++;
            ULog_Stop();
            return;
        }
    }

    n = snprintf(
        buf, sizeof(buf),
        "%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,"
        "%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,"
        "%.3f,%.4f,%.4f,%.2f,%.4f,%.4f,%.2f,%.1f,%.1f,%.1f,"
        "%.1f,%.1f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.0f,%.4f,"
        "%.0f,%.3f,%.2f\r\n",
        ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], ch[8], ch[9],
        ch[10], ch[11], ch[12], ch[13], ch[14], ch[15], ch[16], ch[17], ch[18], ch[19],
        ch[20], ch[21], ch[22], ch[23], ch[24], ch[25], ch[26], ch[27], ch[28], ch[29],
        ch[30], ch[31], ch[32], ch[33], ch[34], ch[35], ch[36], ch[37], ch[38], ch[39],
        ch[40], ch[41], ch[42]);

    if (n <= 0 || (size_t)n >= sizeof(buf)) {
        /* Never transmit a truncated CSV row or read past buf. */
        g_ulog_format_error_count++;
        if (finished) ULog_Stop();
        return;
    }
    g_ulog_last_line_len = (uint16_t)n;
    s_data_sent = 1u;
    ULog_WriteRaw((const uint8_t *)buf, (uint16_t)n);

    /* Write one final status row, then stop sending indefinitely.
     * Actual file sync/close is the external recorder's responsibility. */
    if (finished) {
        ULog_Stop();
    }
}

#else /* ULOG_ENABLE == 0 */
volatile uint32_t g_ulog_tx_error_count;
volatile uint32_t g_ulog_format_error_count;
volatile uint16_t g_ulog_last_line_len;

void ULog_Init(void) {}
void ULog_SetPidHandler(ULogPidHandler handler) { (void)handler; }
void ULog_Poll(const MecanumChassis_t *chassis) { (void)chassis; }
void ULog_SetAppSnapshot(const ULogAppSnapshot *snapshot) { (void)snapshot; }
void ULog_Stop(void) {}
uint8_t ULog_Rearm(void) { return 0u; }
uint8_t ULog_IsRecording(void) { return 0u; }
void ULog_WriteRaw(const uint8_t *data, uint16_t len) { (void)data; (void)len; }
void ULog_Printf(const char *s) { (void)s; }
UART_HandleTypeDef *ULog_GetHandle(void) { return 0; }
void ULog_TxCpltCallback(void) {}
uint8_t ULog_PidBurstStart(void) { return 0u; }
void ULog_PidBurstStop(void) {}
uint8_t ULog_PidBurstActive(void) { return 0u; }
void ULog_PidBurstSampleIsr(const ULogPidSample *sample) { (void)sample; }
void ULog_PidBurstPoll(void) {}
void ULog_PidBurstSetParked(uint8_t parked) { (void)parked; }
uint8_t ULog_TakePidTestRequest(ULogPidTestRequest *request) { (void)request; return 0u; }
void ULog_ReplyPidTest(uint32_t id, const char *status, uint8_t state,
                       uint8_t reason, uint8_t action)
{ (void)id; (void)status; (void)state; (void)reason; (void)action; }
void ULog_ReplyPidTestSession(uint32_t id, const char *status, uint8_t state,
                              uint8_t reason, uint8_t action,
                              uint16_t session, uint32_t started_ms)
{ (void)id; (void)status; (void)state; (void)reason; (void)action;
  (void)session; (void)started_ms; }
void ULog_RxCpltCallback(void) {}
void ULog_ErrorCallback(void) {}
volatile uint32_t g_ulog_pid_burst_overrun;
volatile uint32_t g_ulog_pid_realtime_dropped;
volatile uint32_t g_ulog_pid_quantized_clipped;

#endif
