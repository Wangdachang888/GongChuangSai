#include "app_pid_test.h"
#if APP_PID_TEST_ENABLE
#include "app_pick_fsm.h"
#include "app_stepper_openloop.h"
#include "bsp_servo.h"
#include "race_config.h"
#include <math.h>
#include <string.h>

static const PickConfig s_pick_config = {
    RACE_PICK_ROTATE_HOME_DEG,
    RACE_PICK_ROTATE_PLACE_DEG,
    RACE_PICK_GRIPPER_OPEN_DEG,
    RACE_PICK_GRIPPER_PRECLOSE_DEG,
    RACE_PICK_GRIPPER_CLOSE_DEG,
    RACE_PICK_LIFT_APPROACH_STEPS,
    RACE_PICK_LIFT_DROP_TO_GRAB_STEPS,
    RACE_PICK_FORWARD_TO_170_STEPS,
    RACE_PICK_FORWARD_RESET_LIFT_STEPS,
    RACE_PICK_REVERSE_TO_175_STEPS,
    RACE_PICK_REVERSE_TO_141_STEPS,
    RACE_PICK_REVERSE_TO_175_AFTER_CLOSE_STEPS,
    RACE_PICK_REVERSE_TO_GROUND_STEPS,
    RACE_PICK_REVERSE_RESET_LIFT_STEPS,
    RACE_PICK_LIFT_FREQUENCY_HZ,
    RACE_PICK_LIFT_ACCEL_RPMS,
    RACE_PICK_ROTATE_SPEED_DPS,
    RACE_PICK_ROTATE_ACCEL_DPS2,
    RACE_PICK_GRIPPER_SPEED_DPS,
    RACE_PICK_GRIPPER_ACCEL_DPS2,
    RACE_PICK_LIFT_BEFORE_ROTATE_DONE_MS,
    RACE_PICK_SERVO_TIMEOUT_MS,
    RACE_PICK_LIFT_TIMEOUT_MS,
    RACE_PICK_SETTLE_MS,
    RACE_PICK_DIRECTION_SETTLE_MS,
    RACE_PICK_ROTATE_TRIGGER_STEPS,
    RACE_PICK_REVERSE_ROTATE_TRIGGER_STEPS,
    RACE_PICK_REVERSE_HOME_ROTATE_TRIGGER_STEPS,
    RACE_PICK_FORWARD_CYCLES,
    RACE_PICK_TURNTABLE_SERVO_SPEED_DPS,
    RACE_PICK_TURNTABLE_SERVO_ACCEL_DPS2
};
static PickFsm s_pick;
static uint8_t s_pick_configured, s_pick_slot, s_pick_reverse, s_pick_clockwise, s_pick_initialized;
const PickFsm *AppPidTest_Pick(void) { return &s_pick; }

static MecanumChassis_t *s_chassis;
static AppPidTestStatus s_status;
uint8_t AppPidTest_ConfigurePick(uint8_t slot, uint8_t reverse, uint8_t clockwise)
{
    if (s_status.state != PID_TEST_IDLE || slot < 1U || slot > 3U || reverse > 1U || clockwise > 1U) return 0U;
    s_pick_slot=slot; s_pick_reverse=reverse; s_pick_clockwise=clockwise;
    s_pick_configured=1U;
    return AppPidTest_SelectAction(PID_TEST_ACTION_PICK);
}

static uint32_t s_entered;
static uint8_t s_action;
static uint8_t s_slow_axis;
static int8_t s_slow_sign;
static int8_t s_slow_vx_sign;
static int8_t s_slow_vy_sign;
static float s_slow_speed_mps;
static uint32_t s_slow_duration_ms;
static uint8_t s_auto_phase;
static uint16_t s_auto_level;
static uint16_t s_auto_moving_ms;
static float s_route_speed_mps;
static float s_route_distance_m;
static uint8_t s_route_direction;
static uint32_t s_route_duration_ms;
static float s_route_saved_max_speed;
static uint8_t s_route_speed_saved;
static AppRingAlign s_ring;
static uint8_t s_ring_target = 1u;
static uint32_t s_ring_duration_ms = 30000u;
static float s_ring_saved_tol;
static uint8_t s_ring_tol_saved;

const AppRingAlign *AppPidTest_Ring(void) { return &s_ring; }

static void select_visual_subject(uint8_t material)
{
    if (s_ring.material == material) return;
    /* Different object planes must never inherit the other subject's J. */
    s_ring.config.matrix_00=s_ring.config.matrix_01=0.0f;
    s_ring.config.matrix_10=s_ring.config.matrix_11=0.0f;
    s_ring.calibration_valid=0u;
    s_ring.material=material;
    memset(&s_ring.observed,0,sizeof(s_ring.observed));
}

static uint8_t configure_visual(uint8_t material, uint8_t target, uint8_t mode,
    uint16_t speed_cmps, uint16_t step_mm, uint16_t tolerance_px, uint32_t duration_ms)
{
    if (s_status.state != PID_TEST_IDLE || target < 1u || target > (material ? 6u : 3u) || mode > 2u ||
        speed_cmps < 1u || speed_cmps > 12u || step_mm < 1u || step_mm > 50u ||
        tolerance_px < 1u || tolerance_px > 30u || duration_ms < 1000u ||
        duration_ms > VISION_RING_TOTAL_TIMEOUT_MS) return 0u;
    select_visual_subject(material);
    s_ring_target = target; s_ring.mode = mode; s_ring_duration_ms = duration_ms;
    s_ring.config.max_speed_mps = speed_cmps * .01f;
    s_ring.config.max_step_m = step_mm * .001f;
    s_ring.config.tolerance_x_px = s_ring.config.tolerance_y_px = (float)tolerance_px;
    return AppPidTest_SelectAction(PID_TEST_ACTION_RING);
}

uint8_t AppPidTest_ConfigureRing(uint8_t target, uint8_t mode, uint16_t speed_cmps,
    uint16_t step_mm, uint16_t tolerance_px, uint32_t duration_ms)
{ return configure_visual(0u,target,mode,speed_cmps,step_mm,tolerance_px,duration_ms); }

uint8_t AppPidTest_ConfigureMaterial(uint8_t color, uint8_t mode, uint16_t speed_cmps,
    uint16_t step_mm, uint16_t tolerance_px, uint32_t duration_ms)
{ return configure_visual(1u,color,mode,speed_cmps,step_mm,tolerance_px,duration_ms); }

static uint8_t calibrate_visual(uint8_t material, const float matrix[4])
{
    float det, scale;
    RingAlignConfig cfg;
    uint8_t mode;
    unsigned i;
    if (s_status.state != PID_TEST_IDLE || !matrix) return 0u;
    for (i=0u;i<4u;++i) if (!isfinite(matrix[i]) || fabsf(matrix[i]) > 100000.0f) return 0u;
    det = matrix[0]*matrix[3] - matrix[1]*matrix[2];
    scale = matrix[0]*matrix[0]+matrix[1]*matrix[1]+matrix[2]*matrix[2]+matrix[3]*matrix[3];
    /* Reject almost parallel image axes as well as zero/singular calibration. */
    if (scale < 1.0f || fabsf(det) <= .001f*scale) return 0u;
    select_visual_subject(material);
    cfg = s_ring.config; mode = s_ring.mode;
    cfg.matrix_00=matrix[0]; cfg.matrix_01=matrix[1];
    cfg.matrix_10=matrix[2]; cfg.matrix_11=matrix[3];
    AppRingAlign_Init(&s_ring, Vision_GetDefault(), s_chassis, &cfg);
    s_ring.mode=mode;
    s_ring.material=material;
    return s_ring.calibration_valid;
}

uint8_t AppPidTest_CalibrateRing(const float matrix[4])
{ return calibrate_visual(0u,matrix); }
uint8_t AppPidTest_CalibrateMaterial(const float matrix[4])
{ return calibrate_visual(1u,matrix); }

static float auto_motion_projection(void)
{
    if (!s_chassis) return 0.0f;
    if (s_slow_axis == 2u) return s_chassis->omega_actual * (float)s_slow_sign;
    if (s_slow_axis == 3u)
        return s_chassis->vx_actual * (float)s_slow_vx_sign +
               s_chassis->vy_actual * (float)s_slow_vy_sign;
    if (s_slow_axis == 0u) return s_chassis->vx_actual * s_slow_sign;
    return s_chassis->vy_actual * s_slow_sign;
}

static void auto_open_loop_command(void)
{
    const float vx = s_slow_axis == 0u ? (float)s_slow_sign :
                     s_slow_axis == 3u ? (float)s_slow_vx_sign : 0.0f;
    const float vy = s_slow_axis == 1u ? (float)s_slow_sign :
                     s_slow_axis == 3u ? (float)s_slow_vy_sign : 0.0f;
    const float omega = s_slow_axis == 2u ? (float)s_slow_sign : 0.0f;
    const float coeff[4] = {vx-vy-s_chassis->L*omega,
                            vx+vy+s_chassis->L*omega,
                            vx+vy-s_chassis->L*omega,
                            vx-vy+s_chassis->L*omega};
    Motor_t *m[4] = {s_chassis->motor_lf,s_chassis->motor_rf,
                     s_chassis->motor_lb,s_chassis->motor_rb};
    float max_coeff = 0.0f;
    unsigned i;
    for (i=0u;i<4u;++i) if (fabsf(coeff[i]) > max_coeff) max_coeff=fabsf(coeff[i]);
    if (max_coeff <= 0.0f) return;
    {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        for (i=0u;i<4u;++i) {
        float pwm = 0.0f;
        if (fabsf(coeff[i]) > 1e-6f) {
            pwm = (float)(s_auto_level) + m[i]->deadzone;
            pwm *= coeff[i] / max_coeff;
            if (pwm > m[i]->output_max) pwm = m[i]->output_max;
            if (pwm < -m[i]->output_max) pwm = -m[i]->output_max;
        }
        Motor_SetOpenLoopOutput(m[i], pwm);
        }
        __set_PRIMASK(irq);
    }
}

/* Normal: initial zero, (A,B,C)x3 with six levels each, final zero.
 * Creep retains its separate (+,0,-,0)x3 diagnostic. No PID resets. */
static uint8_t final_step(void)
{
    if (s_action == PID_TEST_ACTION_ROUTE) return 0u;
    if (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY) return 2u;
    if (s_action == PID_TEST_ACTION_DEADZONE) return 102u;
    if (s_action == PID_TEST_ACTION_SLOW) return 2u;
    return (s_action == PID_TEST_ACTION_CREEP || s_action == PID_TEST_ACTION_STALL) ? 13u : 55u;
}
static uint32_t duration(uint8_t step)
{
    static const uint16_t hold[6] = {500u,1000u,1500u,500u,1000u,1500u};
    /* Auto deadzone uses a 100 ms staircase, including its initial zero
     * plateau. Keep this before the generic step-0 warm-up rule. */
    if (s_action == PID_TEST_ACTION_AUTO_DEADZONE) return 100u;
    if (s_action == PID_TEST_ACTION_ROUTE) return s_route_duration_ms;
    if (step == 0u) return (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY) ? APP_PID_TEST_FR_WARMUP_MS : 1000u;
    if (step == final_step()) return (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY) ? APP_PID_TEST_FR_SETTLE_MS : 1000u;
    if (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY) return APP_PID_TEST_FR_ACTIVE_MS;
    if (s_action == PID_TEST_ACTION_DEADZONE) return 1000u;
    if (s_action == PID_TEST_ACTION_SLOW) return step == 1u ? s_slow_duration_ms : 1000u;
    if (s_action == PID_TEST_ACTION_CREEP || s_action == PID_TEST_ACTION_STALL) return (step & 1u) ? 4000u : 1000u;
    return hold[(step - 1u) % 6u];
}

static void command(uint32_t elapsed_ms)
{
    float v = 0.0f;
    float omega = 0.0f, vx = 0.0f, vy = 0.0f;
    uint32_t irq;
    if (s_action == PID_TEST_ACTION_ROUTE || s_action == PID_TEST_ACTION_RING) return;
    if (s_action == PID_TEST_ACTION_DEADZONE) {
        /* Open-loop trapezoid: 0 for 1s, +20…+1000 in 20-count steps,
         * 0 for 1s, -20…-1000, then 0 for 1s. Every level lasts 1s. */
        float pwm = 0.0f;
        if (s_status.step >= 1u && s_status.step <= 50u)
            pwm = (float)s_status.step * 20.0f;
        else if (s_status.step >= 52u && s_status.step <= 101u)
            pwm = -(float)(s_status.step - 51u) * 20.0f;
        irq = __get_PRIMASK();
        __disable_irq();
        Motor_SetOpenLoopOutput(s_chassis->motor_lf, pwm);
        Motor_SetOpenLoopOutput(s_chassis->motor_rf, pwm);
        Motor_SetOpenLoopOutput(s_chassis->motor_lb, pwm);
        Motor_SetOpenLoopOutput(s_chassis->motor_rb, pwm);
        __set_PRIMASK(irq);
        return;
    }
    if (s_action == PID_TEST_ACTION_AUTO_DEADZONE) {
        auto_open_loop_command();
        return;
    }
    if (s_status.step > 0u && s_status.step < final_step()) {
        if (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY) {
            const float t = (float)elapsed_ms * 0.001f;
            /* DFT-bin frequencies for a 1024-sample / 5 ms window. */
            v = APP_PID_TEST_FR_BASE_MPS + APP_PID_TEST_FR_AMPLITUDE_MPS *
                (sinf(2.0f * 3.14159265359f * 0.390625f * t) +
                 sinf(2.0f * 3.14159265359f * 0.78125f * t) +
                 sinf(2.0f * 3.14159265359f * 1.5625f * t) +
                 sinf(2.0f * 3.14159265359f * 2.34375f * t));
        } else if (s_action == PID_TEST_ACTION_SLOW) {
            v = s_slow_sign * s_slow_speed_mps;
        } else if (s_action == PID_TEST_ACTION_CREEP || s_action == PID_TEST_ACTION_STALL) {
            const float speed = s_action == PID_TEST_ACTION_STALL ? 0.003f : s_status.speed_mps;
            if ((s_status.step % 4u) == 1u) v = speed;
            else if ((s_status.step % 4u) == 3u) v = -speed;
        } else {
            static const uint8_t order[18] = {0,1,0,2,1,2, 1,0,2,0,1,2, 2,1,0,1,2,0};
            static const float levels[3] = {APP_PID_TEST_LOW_MPS,
                APP_PID_TEST_MID_MPS, APP_PID_TEST_HIGH_MPS};
            static const float speed_levels[3] = {0.030f, 0.060f, 0.090f};
            const float *selected = s_action == PID_TEST_ACTION_SPEED ? speed_levels : levels;
            v = APP_PID_TEST_DIRECTION * selected[order[(s_status.step - 1u) % 18u]];
        }
    }
    irq = __get_PRIMASK();
    __disable_irq();
    if (s_status.axis == 2u && s_chassis->L > 0.0f)
        omega = v / s_chassis->L;
    else if (s_status.axis == 3u) {
        vx = v * 0.7071067812f * (float)s_slow_vx_sign;
        vy = v * 0.7071067812f * (float)s_slow_vy_sign;
    } else {
        vx = s_status.axis == 0u ? v : 0.0f;
        vy = s_status.axis == 1u ? v : 0.0f;
    }
    Mecanum_SetBodySpeed(s_chassis, vx, vy, omega);
    __set_PRIMASK(irq);
}

void AppPidTest_Stop(AppPidTestReason reason)
{
    uint32_t irq;
    if (!s_chassis || s_status.state != PID_TEST_RUNNING) return;
    if (s_action == PID_TEST_ACTION_RING) {
        char error[sizeof(s_ring.vision->last_error)];
        memcpy(error,s_ring.vision->last_error,sizeof(error));
        if (s_ring.active) AppRingAlign_Cancel(&s_ring);
        if (!Vision_RingSucceeded(s_ring.vision)) {
            (void)Vision_Cancel(s_ring.vision);
            s_ring.vision->phase=VISION_WAIT_IDLE;
        }
        if (reason == PID_TEST_REASON_VISION)
            memcpy(s_ring.vision->last_error,error,sizeof(error));
        else if (reason == PID_TEST_REASON_COMPLETE) s_ring.vision->last_error[0]='\0';
    }
    if (s_action == PID_TEST_ACTION_PICK) {
        if (reason != PID_TEST_REASON_COMPLETE) {
            PickFsm_Abort(&s_pick);
            Servo_DisableAll();
        }
        s_pick_configured=0U;
    }
    s_status.reason = reason;
    s_status.state = reason == PID_TEST_REASON_COMPLETE ? PID_TEST_DONE :
        reason == PID_TEST_REASON_MANUAL ? PID_TEST_CANCELLED :
        reason == PID_TEST_REASON_TIMEOUT ? PID_TEST_TIMEOUT : PID_TEST_FAULT;
    irq = __get_PRIMASK();
    __disable_irq();
    Mecanum_Stop(s_chassis);
    Motor_Stop(s_chassis->motor_lf);
    Motor_Stop(s_chassis->motor_rf);
    Motor_Stop(s_chassis->motor_lb);
    Motor_Stop(s_chassis->motor_rb);
    if (s_ring_tol_saved) {
        s_chassis->position_tol = s_ring_saved_tol;
        s_ring_tol_saved = 0u;
    }
    if (s_route_speed_saved) {
        s_chassis->max_speed = s_route_saved_max_speed;
        s_route_speed_saved = 0u;
    }
    __set_PRIMASK(irq);
}

static void ring_stop(void *user)
{
    MecanumChassis_t *c=(MecanumChassis_t *)user;
    if (!c) return;
    Mecanum_Stop(c);
    Motor_Stop(c->motor_lf); Motor_Stop(c->motor_rf);
    Motor_Stop(c->motor_lb); Motor_Stop(c->motor_rb);
}

void AppPidTest_Init(MecanumChassis_t *chassis)
{
    const RingAlignConfig ring_cfg = {0,0,0,0,.35f,.010f,.001f,.05f,.35f,8,8};
    s_chassis = chassis;
    s_pick_configured=s_pick_initialized=0U;
    PickFsm_Init(&s_pick, &s_pick_config);
    Vision_Init(Vision_GetDefault(),0,ring_stop,chassis);
    AppRingAlign_Init(&s_ring, Vision_GetDefault(), chassis, &ring_cfg);
    s_ring_target=1u; s_ring_duration_ms=30000u; s_ring_tol_saved=0u;
#if defined(APP_PID_TEST_HOST)
    /* Host fixtures retain the historical step profile so they continue to
     * exercise the original safety/state-machine contract. */
    s_action = APP_PID_TEST_CREEP ? PID_TEST_ACTION_CREEP : PID_TEST_ACTION_STEP;
#else
    s_action = APP_PID_TEST_FREQUENCY ? PID_TEST_ACTION_BODE :
        (APP_PID_TEST_CREEP ? PID_TEST_ACTION_CREEP : PID_TEST_ACTION_STEP);
#endif
    s_status = (AppPidTestStatus){PID_TEST_IDLE, PID_TEST_REASON_NONE,
        0u, APP_PID_TEST_AXIS, s_action, APP_PID_TEST_CREEP ? APP_PID_TEST_SPEED_MPS : APP_PID_TEST_HIGH_MPS, 0u};
    s_slow_axis = 0u;
    s_slow_sign = 1;
    s_slow_vx_sign = 1;
    s_slow_vy_sign = 1;
    s_slow_speed_mps = 0.05f;
    s_slow_duration_ms = 8000u;
    s_auto_phase = 0u;
    s_auto_level = 0u;
    s_auto_moving_ms = 0u;
    s_route_speed_mps = 0.10f;
    s_route_distance_m = 0.50f;
    s_route_direction = 0u;
    s_route_duration_ms = 15000u;
    s_route_saved_max_speed = 0.0f;
    s_route_speed_saved = 0u;
    if (!chassis || !chassis->motor_lf || !chassis->motor_rf ||
        !chassis->motor_lb || !chassis->motor_rb ||
        !isfinite(s_status.speed_mps) || s_status.speed_mps <= 0.0f ||
        !isfinite(chassis->max_speed) || s_status.speed_mps > chassis->max_speed ||
        (APP_PID_TEST_CREEP ?
         (s_status.speed_mps != 0.006f && s_status.speed_mps != 0.012f) :
         (!isfinite(APP_PID_TEST_LOW_MPS) || !isfinite(APP_PID_TEST_MID_MPS) ||
          APP_PID_TEST_LOW_MPS <= 0.0f ||
          APP_PID_TEST_LOW_MPS >= APP_PID_TEST_MID_MPS ||
          APP_PID_TEST_MID_MPS >= APP_PID_TEST_HIGH_MPS))) {
        s_status.state = PID_TEST_FAULT;
        s_status.reason = PID_TEST_REASON_CONFIG;
    }
}

uint8_t AppPidTest_SelectAction(uint8_t action)
{
    if (action > PID_TEST_ACTION_PICK || s_status.state == PID_TEST_RUNNING) return 0u;
    s_action = action;
    s_status.action = action;
    s_status.step = 0u;
    s_status.reason = PID_TEST_REASON_NONE;
    s_status.axis = action == PID_TEST_ACTION_SLOW ? s_slow_axis : APP_PID_TEST_AXIS;
    s_status.speed_mps = (action == PID_TEST_ACTION_RING) ? s_ring.config.max_speed_mps :
        (action == PID_TEST_ACTION_SLOW) ? s_slow_speed_mps :
        (action == PID_TEST_ACTION_ROUTE) ? s_route_speed_mps :
        (action == PID_TEST_ACTION_CREEP) ? 0.006f :
        (action == PID_TEST_ACTION_STALL ? 0.003f :
         (action == PID_TEST_ACTION_DEADZONE ? 0.0f :
         (action == PID_TEST_ACTION_AUTO_DEADZONE ? 0.0f :
         (action == PID_TEST_ACTION_SPEED ? 0.09f : APP_PID_TEST_HIGH_MPS))));
    return 1u;
}

uint8_t AppPidTest_ConfigureRoute(uint16_t speed_cmps, uint8_t direction,
                                   uint16_t distance_cm, uint32_t duration_ms)
{
    if (s_status.state == PID_TEST_RUNNING || speed_cmps < 1u || speed_cmps > 200u ||
        distance_cm < 1u || distance_cm > 1000u || duration_ms < 100u ||
        duration_ms > 600000u || (direction > 3u && direction < 6u) || direction > 9u)
        return 0u;
    s_route_speed_mps = (float)speed_cmps * 0.01f;
    s_route_distance_m = (float)distance_cm * 0.01f;
    s_route_direction = direction;
    s_route_duration_ms = duration_ms;
    /* Applying the route form selects the route action as well.  Without
     * this, the parameters were accepted while the next generic RUN command
     * could still execute the previously selected action. */
    s_action = PID_TEST_ACTION_ROUTE;
    s_status.action = PID_TEST_ACTION_ROUTE;
    s_status.axis = APP_PID_TEST_AXIS;
    s_status.speed_mps = s_route_speed_mps;
    return 1u;
}

uint8_t AppPidTest_ConfigureSlow(uint16_t speed_cmps, uint8_t direction, uint32_t duration_ms)
{
    if (s_status.state == PID_TEST_RUNNING || speed_cmps < 1u || speed_cmps > 200u || direction > 9u || duration_ms < 100u || duration_ms > 600000u)
        return 0u;
    s_slow_speed_mps = (float)speed_cmps * 0.01f;
    s_slow_duration_ms = duration_ms;
    s_slow_axis = direction >= 6u ? 3u : (direction >= 4u ? 2u :
                    (direction >= 2u ? 1u : 0u));
    s_slow_sign = (direction == 1u || direction == 3u || direction == 5u) ? -1 : 1;
    if (direction >= 6u) {
        s_slow_vx_sign = (direction == 8u || direction == 9u) ? -1 : 1;
        s_slow_vy_sign = (direction == 7u || direction == 9u) ? -1 : 1;
    }
    s_status.speed_mps = s_slow_speed_mps;
    s_status.axis = s_slow_axis;
    s_auto_phase = 0u;
    s_auto_level = 0u;
    s_auto_moving_ms = 0u;
    return 1u;
}

uint8_t AppPidTest_Rearm(void)
{
    Motor_t *motors[4]; unsigned i;
    if (s_status.state != PID_TEST_DONE && s_status.state != PID_TEST_CANCELLED &&
        s_status.state != PID_TEST_TIMEOUT && s_status.state != PID_TEST_FAULT) return 0u;
    if (!s_chassis || !s_chassis->enable || s_chassis->mode != 0u ||
        s_chassis->vx_target != 0.0f || s_chassis->vy_target != 0.0f ||
        s_chassis->omega_target != 0.0f) return 0u;
    motors[0]=s_chassis->motor_lf; motors[1]=s_chassis->motor_rf;
    motors[2]=s_chassis->motor_lb; motors[3]=s_chassis->motor_rb;
    for (i=0u;i<4u;++i) if (!motors[i] || motors[i]->target_cmd != 0.0f ||
        motors[i]->target_speed != 0.0f || motors[i]->output != 0.0f ||
        !isfinite(motors[i]->actual_speed) || fabsf(motors[i]->actual_speed) >= 10.0f) return 0u;
    s_status.state=PID_TEST_IDLE; s_status.reason=PID_TEST_REASON_NONE;
    s_status.step=0u; s_status.started_ms=0u; s_entered=0u;
    s_status.action=s_action;
    return 1u;
}

uint8_t AppPidTest_Start(uint32_t now)
{
    uint32_t irq;
    if (s_status.state != PID_TEST_IDLE || !s_chassis || !s_chassis->enable)
        return 0u;
    if (s_action == PID_TEST_ACTION_PICK) {
        if (!s_pick_configured) return 0U;
        if (!s_pick_initialized) {
            AppStepper_Init(); Servo_Init(); Servo_Disable(SERVO_3);
            s_pick_initialized=1U;
        }
        PickFsm_Init(&s_pick, &s_pick_config);
        Mecanum_Stop(s_chassis);
        if (!PickFsm_StartSlot(&s_pick,s_pick_slot,s_pick_reverse,s_pick_clockwise,now)) return 0U;
        s_pick_configured=0U;
        s_status.started_ms=s_entered=now; s_status.state=PID_TEST_RUNNING;
        return 1U;
    }
    if (s_action == PID_TEST_ACTION_RING) {
        if (s_ring.mode != RING_ALIGN_OBSERVE && (!s_ring.calibration_valid ||
            s_chassis->pid_x.kp <= 0.0f || s_chassis->pid_y.kp <= 0.0f)) return 0u;
        if (!AppRingAlign_Start(&s_ring, s_ring_target, now)) return 0u;
        s_ring_saved_tol=s_chassis->position_tol; s_ring_tol_saved=1u;
        s_chassis->position_tol=fminf(s_ring_saved_tol,.0005f);
        s_status.started_ms=s_entered=now; s_status.state=PID_TEST_RUNNING;
        return 1u;
    }
    s_status.started_ms = s_entered = now;
    if (s_action == PID_TEST_ACTION_ROUTE) {
        float dx = 0.0f, dy = 0.0f, theta, c, s, x, y;
        const float d = s_route_distance_m * 0.7071067812f;
        if (s_route_direction == 0u) dx = s_route_distance_m;
        else if (s_route_direction == 1u) dx = -s_route_distance_m;
        else if (s_route_direction == 2u) dy = s_route_distance_m;
        else if (s_route_direction == 3u) dy = -s_route_distance_m;
        else if (s_route_direction == 6u) { dx = d; dy = d; }
        else if (s_route_direction == 7u) { dx = d; dy = -d; }
        else if (s_route_direction == 8u) { dx = -d; dy = d; }
        else if (s_route_direction == 9u) { dx = -d; dy = -d; }
        /* Direction names follow the body axes, just like action 6.  Take a
         * coherent pose snapshot before converting the displacement to the
         * world frame used by the existing position controller. */
        irq = __get_PRIMASK(); __disable_irq();
        x = s_chassis->x_pos; y = s_chassis->y_pos; theta = s_chassis->theta_pos;
        __set_PRIMASK(irq);
        c = cosf(theta); s = sinf(theta);
        x += c * dx - s * dy;
        y += s * dx + c * dy;
        irq = __get_PRIMASK(); __disable_irq();
        s_route_saved_max_speed = s_chassis->max_speed;
        s_route_speed_saved = 1u;
        if (s_route_speed_mps < s_chassis->max_speed) s_chassis->max_speed = s_route_speed_mps;
        s_chassis->body_frame = 0u;
        Mecanum_SetPositionMode(s_chassis, x, y, theta);
        s_status.state = PID_TEST_RUNNING;
        __set_PRIMASK(irq);
        return 1u;
    }
    if (s_action == PID_TEST_ACTION_DEADZONE) Mecanum_Stop(s_chassis);
    if (s_action == PID_TEST_ACTION_AUTO_DEADZONE) {
        Mecanum_Stop(s_chassis);
        s_auto_phase = 0u;
        s_auto_level = 0u;
        s_auto_moving_ms = 0u;
    }
    s_status.state = PID_TEST_RUNNING;
    /* Publish the initial zero target as a normal main-loop command.  This
     * makes the first phase explicit and keeps the safety gate observable. */
    command(0u);
    return 1u;
}

void AppPidTest_Poll(uint32_t now, AppPidTestReason fault)
{
    if (s_status.state != PID_TEST_RUNNING) return;
    if (fault != PID_TEST_REASON_NONE) { AppPidTest_Stop(fault); return; }
    if (s_action == PID_TEST_ACTION_PICK) {
        PickFsm_Poll(&s_pick,now);
        s_status.step=(uint8_t)s_pick.state;
        if (PickFsm_IsDone(&s_pick)) AppPidTest_Stop(PID_TEST_REASON_COMPLETE);
        else if (s_pick.state == PICK_FAULT) AppPidTest_Stop(PID_TEST_REASON_CONFIG);
        else if ((uint32_t)(now-s_status.started_ms)>=180000U) AppPidTest_Stop(PID_TEST_REASON_TIMEOUT);
        return;
    }
    if (s_action == PID_TEST_ACTION_RING) {
        if (Vision_RingFailed(s_ring.vision)) {
            AppRingAlign_Poll(&s_ring,now);
            AppPidTest_Stop(PID_TEST_REASON_VISION);
            return;
        }
        if (Vision_RingSucceeded(s_ring.vision)) {
            AppRingAlign_Poll(&s_ring,now);
            AppPidTest_Stop(PID_TEST_REASON_COMPLETE);
            return;
        }
        if ((uint32_t)(now-s_status.started_ms) >= s_ring_duration_ms) {
            /* STARTED/ACK alone do not prove recognition. observed.target is
             * populated only after a matching, fresh POS has been consumed. */
            if (s_ring.observed.target == 0u) {
                Vision_RingFail(s_ring.vision,"RING_NO_OBSERVATION");
                AppRingAlign_Poll(&s_ring,now);
                AppPidTest_Stop(PID_TEST_REASON_VISION);
                return;
            }
            /* A timed observation/tracking run is not a successful run if
             * its final view is missing/stale. Never label an unfinished
             * physical correction as ordinary tracking completion. */
            if (s_ring.mode == RING_ALIGN_SINGLE ||
                Vision_GetRingState(s_ring.vision)==VISION_RING_MOVING) {
                AppPidTest_Stop(PID_TEST_REASON_TIMEOUT);
                return;
            }
            if (!s_ring.observed.valid || s_ring.vision->ring.observation_lost ||
                (uint32_t)(now-s_ring.observed.time_ms)>VISION_POS_TIMEOUT_MS) {
                Vision_RingFail(s_ring.vision,"RING_FINAL_OBSERVATION_LOST");
                AppRingAlign_Poll(&s_ring,now);
                AppPidTest_Stop(PID_TEST_REASON_VISION);
                return;
            }
            AppPidTest_Stop(PID_TEST_REASON_COMPLETE);
            return;
        }
        if (Vision_GetRingState(s_ring.vision) == VISION_RING_MOVING &&
            (uint32_t)(now-Vision_RingStepStartedAt(s_ring.vision)) >
                VISION_RING_STEP_TIMEOUT_MS + (uint32_t)(3000.0f*s_ring.config.max_step_m/s_ring.config.max_speed_mps))
            Vision_RingFail(s_ring.vision,"RING_MOVE_TIMEOUT");
        AppRingAlign_Poll(&s_ring,now);
        s_status.step=(uint8_t)Vision_RingStep(s_ring.vision);
        if (AppRingAlign_Succeeded(&s_ring)) AppPidTest_Stop(PID_TEST_REASON_COMPLETE);
        else if (AppRingAlign_Failed(&s_ring)) AppPidTest_Stop(PID_TEST_REASON_VISION);
        return;
    }
    if (s_action == PID_TEST_ACTION_ROUTE) {
        if (Mecanum_IsTargetReached(s_chassis)) {
            AppPidTest_Stop(PID_TEST_REASON_COMPLETE);
            return;
        }
        if ((uint32_t)(now - s_status.started_ms) >= s_route_duration_ms) {
            AppPidTest_Stop(PID_TEST_REASON_TIMEOUT);
            return;
        }
        return;
    }
    /* A delayed Poll never compresses/skips multiple motion phases. */
    {
        uint32_t timeout_ms = 70000u;
        if (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY)
            timeout_ms = APP_PID_TEST_FR_WARMUP_MS + APP_PID_TEST_FR_ACTIVE_MS + APP_PID_TEST_FR_SETTLE_MS + 5000u;
        else if (s_action == PID_TEST_ACTION_CREEP) timeout_ms = 40000u;
        else if (s_action == PID_TEST_ACTION_DEADZONE) timeout_ms = 110000u;
        else if (s_action == PID_TEST_ACTION_AUTO_DEADZONE) timeout_ms = 125000u;
        else if (s_action == PID_TEST_ACTION_SLOW) timeout_ms = s_slow_duration_ms + 5000u;
        if ((uint32_t)(now - s_status.started_ms) >= timeout_ms) {
        AppPidTest_Stop(PID_TEST_REASON_TIMEOUT);
        return;
        }
    }
    if (s_action == PID_TEST_ACTION_AUTO_DEADZONE) {
        const float motion = auto_motion_projection();
        if (s_auto_phase == 0u && motion > (s_slow_axis == 2u ? 0.02f : 0.002f)) {
            if (s_auto_moving_ms < 1000u) s_auto_moving_ms += 10u;
            if (s_auto_moving_ms >= 200u) {
                s_auto_phase = 1u;
                s_auto_moving_ms = 0u;
            }
        } else if (s_auto_phase == 0u) {
            s_auto_moving_ms = 0u;
        }
        if ((uint32_t)(now - s_entered) >= duration(s_status.step)) {
            s_entered = now;
            if (s_auto_phase == 0u) {
                if (s_auto_level <= 995u) s_auto_level = (uint16_t)(s_auto_level + 5u);
                else s_auto_phase = 1u;
            } else if (s_auto_level >= 5u) {
                s_auto_level = s_auto_level >= 5u ? (uint16_t)(s_auto_level - 5u) : 0u;
            } else {
                s_auto_level = 0u;
                AppPidTest_Stop(PID_TEST_REASON_COMPLETE);
                return;
            }
            command((uint32_t)(now - s_status.started_ms));
        }
        return;
    }
    if ((uint32_t)(now - s_entered) >= duration(s_status.step)) {
        if (s_status.step == final_step()) { AppPidTest_Stop(PID_TEST_REASON_COMPLETE); return; }
        ++s_status.step;
        s_entered = now;
        command((uint32_t)(now - s_status.started_ms));
    }
    if (s_action == PID_TEST_ACTION_BODE && APP_PID_TEST_FREQUENCY && s_status.step == 1u)
        command((uint32_t)(now - s_status.started_ms - APP_PID_TEST_FR_WARMUP_MS));
}

const AppPidTestStatus *AppPidTest_Status(void) { return &s_status; }
#endif
