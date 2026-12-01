#ifndef APP_PID_TEST_H
#define APP_PID_TEST_H

#include "app_mode.h"
#if APP_PID_TEST_ENABLE
#include "mecanum_chassis.h"
#include "app_ring_align.h"
#include "app_pick_fsm.h"

typedef enum {
    PID_TEST_IDLE, PID_TEST_RUNNING, PID_TEST_DONE,
    PID_TEST_CANCELLED, PID_TEST_TIMEOUT, PID_TEST_FAULT
} AppPidTestState;
typedef enum {
    PID_TEST_REASON_NONE, PID_TEST_REASON_COMPLETE, PID_TEST_REASON_MANUAL,
    PID_TEST_REASON_TIMEOUT, PID_TEST_REASON_IMU, PID_TEST_REASON_LOOP,
    PID_TEST_REASON_FEEDBACK, PID_TEST_REASON_CONFIG, PID_TEST_REASON_CAPTURE,
    PID_TEST_REASON_VISION
} AppPidTestReason;
typedef enum {
    PID_TEST_ACTION_BODE = 0,
    PID_TEST_ACTION_STEP = 1,
    PID_TEST_ACTION_CREEP = 2,
    PID_TEST_ACTION_SPEED = 3,
    PID_TEST_ACTION_STALL = 4,
    PID_TEST_ACTION_DEADZONE = 5,
    PID_TEST_ACTION_SLOW = 6,
    PID_TEST_ACTION_AUTO_DEADZONE = 7,
    PID_TEST_ACTION_ROUTE = 8,
    PID_TEST_ACTION_RING = 9,
    PID_TEST_ACTION_PICK = 10
} AppPidTestAction;
typedef struct {
    AppPidTestState state;
    AppPidTestReason reason;
    uint8_t step, axis;
    uint8_t action;
    float speed_mps;
    uint32_t started_ms;
} AppPidTestStatus;

/* One run per init/MCU reset. Caller owns physical input and acquisition gates.
 * All calls main-loop-only. Fault is explicit, not inferred from low wheel speed. */
void AppPidTest_Init(MecanumChassis_t *chassis);
uint8_t AppPidTest_Start(uint32_t now);
uint8_t AppPidTest_SelectAction(uint8_t action);
/* Configure the independent low-speed closed-loop deadzone check.
 * speed_cmps is 1..200; duration_ms is 100..600000; direction: 0=forward (+X), 1=reverse (-X),
 * 2=left (+Y), 3=right (-Y), 4=rotate-left, 5=rotate-right,
 * 6=front-left (+X,+Y), 7=front-right (+X,-Y),
 * 8=rear-left (-X,+Y), 9=rear-right (-X,-Y).
 * Diagonal speed is the requested resultant chassis speed; vx/vy each use
 * speed / sqrt(2), so the resultant remains speed_cmps. */
uint8_t AppPidTest_ConfigureSlow(uint16_t speed_cmps, uint8_t direction, uint32_t duration_ms);
/* Configure an independent position-loop route test. Body direction: 0=+X,
 * 1=-X, 2=+Y, 3=-Y, 6..9=diagonals. distance is cm, speed is cm/s. */
uint8_t AppPidTest_ConfigureRoute(uint16_t speed_cmps, uint8_t direction,
                                   uint16_t distance_cm, uint32_t duration_ms);
uint8_t AppPidTest_Rearm(void);
uint8_t AppPidTest_ConfigureRing(uint8_t target, uint8_t mode, uint16_t speed_cmps,
    uint16_t step_mm, uint16_t tolerance_px, uint32_t duration_ms);
uint8_t AppPidTest_CalibrateRing(const float matrix[4]);
uint8_t AppPidTest_ConfigureMaterial(uint8_t color, uint8_t mode, uint16_t speed_cmps,
    uint16_t step_mm, uint16_t tolerance_px, uint32_t duration_ms);
uint8_t AppPidTest_CalibrateMaterial(const float matrix[4]);
const AppRingAlign *AppPidTest_Ring(void);
uint8_t AppPidTest_ConfigurePick(uint8_t slot, uint8_t reverse, uint8_t clockwise);
const PickFsm *AppPidTest_Pick(void);
void AppPidTest_Poll(uint32_t now, AppPidTestReason fault);
void AppPidTest_Stop(AppPidTestReason reason);
const AppPidTestStatus *AppPidTest_Status(void);
#endif
#endif
