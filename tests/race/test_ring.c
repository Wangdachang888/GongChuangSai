#include "board.h"
#include "app_ring_align.h"
#include "vision.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart3 = {USART3};
static uint32_t s_irq;
static uint32_t s_now;
static MecanumChassis_t s_chassis;
static char s_last_tx[192];
static size_t s_last_tx_length;

uint32_t __get_PRIMASK(void) { return s_irq; }
void __disable_irq(void) { s_irq = 1U; }
void __set_PRIMASK(uint32_t mask) { s_irq = mask; }
uint32_t HAL_GetTick(void) { return s_now; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *byte, uint16_t length)
{ (void)uart; (void)byte; (void)length; return HAL_OK; }
int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *byte, uint16_t length)
{ (void)uart; (void)byte; (void)length; return HAL_OK; }

void Mecanum_Stop(MecanumChassis_t *chassis) { chassis->mode = 0U; }
void Mecanum_SetSpeedLimit(MecanumChassis_t *chassis, float linear, float angular)
{ chassis->max_speed = linear; chassis->max_omega = angular; }
void Mecanum_SetPositionMode(MecanumChassis_t *chassis, float x, float y, float yaw)
{
    chassis->x_target = x;
    chassis->y_target = y;
    chassis->theta_target = yaw;
    chassis->mode = 1U;
    chassis->target_reached = 0U;
}
void Mecanum_GetPosition(MecanumChassis_t *chassis, float *x, float *y, float *theta)
{ *x = chassis->x_pos; *y = chassis->y_pos; *theta = chassis->theta_pos; }
void Mecanum_GetVelocity(MecanumChassis_t *chassis, float *vx, float *vy, float *omega)
{ *vx = chassis->vx_actual; *vy = chassis->vy_actual; *omega = chassis->omega_actual; }
uint8_t Mecanum_IsTargetReached(MecanumChassis_t *chassis)
{ return chassis->target_reached; }

static void tx_capture(const uint8_t *data, size_t length, void *user)
{
    (void)user;
    assert(length < sizeof(s_last_tx));
    memcpy(s_last_tx, data, length);
    s_last_tx[length] = '\0';
    s_last_tx_length = length;
}

static unsigned char checksum(const char *text)
{
    unsigned char result = 0U;
    while (*text != '\0') result ^= (unsigned char)*text++;
    return result;
}

static void receive_frame(VisionContext *vision, unsigned sequence, const char *body)
{
    char header[160];
    char frame[192];
    int frame_length;
    unsigned index;
    snprintf(header, sizeof(header), "%u,%u,%s", sequence,
             (unsigned)strlen(body), body);
    frame_length = snprintf(frame, sizeof(frame), "@%s*%02X\n", header,
                             (unsigned)checksum(header));
    for (index = 0U; index < (unsigned)frame_length; index++)
        Vision_RxByte(vision, (uint8_t)frame[index], s_now);
    Vision_Poll(vision, s_now);
}

static void receive_position(VisionContext *vision, unsigned sequence,
                             unsigned step, int dx, int dy)
{
    char body[96];
    snprintf(body, sizeof(body), "POS,RING,2,%d,%d,160,120,1,%u", dx, dy, step);
    receive_frame(vision, sequence, body);
}

static void test_stop(void *user) { Mecanum_Stop((MecanumChassis_t *)user); }

static void start_fixture(VisionContext *v, AppRingAlign *a,
                          const RingAlignConfig *config, uint8_t mode)
{
    memset(&s_chassis,0,sizeof(s_chassis));
    s_chassis.max_speed=.20f;s_chassis.max_omega=1.0f;s_now=1000U;
    Vision_Init(v,tx_capture,test_stop,&s_chassis);v->ready=1U;
    AppRingAlign_Init(a,v,&s_chassis,config);a->mode=mode;
    assert(AppRingAlign_Start(a,2U,s_now));
    receive_frame(v,1U,"ACK,ALIGN,2,1");
}

static void test_feedback_and_deadlines(const RingAlignConfig *config)
{
    VisionContext v;AppRingAlign a;unsigned fault;
    start_fixture(&v,&a,config,RING_ALIGN_OBSERVE);
    s_now+=3000U;AppRingAlign_Poll(&a,s_now);
    assert(a.active && v.ring.state==VISION_RING_WAIT_POS && s_chassis.mode==0U);
    s_now=1000U+VISION_RING_ACQUIRE_TIMEOUT_MS+1U;AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !strcmp(v.last_error,"RING_ACQUIRE_TIMEOUT"));

    start_fixture(&v,&a,config,RING_ALIGN_OBSERVE);
    receive_position(&v,2U,0U,30,10);AppRingAlign_Poll(&a,s_now);
    assert(a.observed.valid && v.ring.step_id==1U);
    receive_frame(&v,3U,"LOST,RING,1");AppRingAlign_Poll(&a,s_now);
    assert(a.observed.valid); /* Wrong target cannot invalidate this task. */
    receive_frame(&v,4U,"LOST,RING,2");AppRingAlign_Poll(&a,s_now);
    assert(!a.observed.valid && a.active && v.ring.state==VISION_RING_WAIT_POS);
    s_now+=100U;receive_position(&v,5U,1U,20,8);AppRingAlign_Poll(&a,s_now);
    assert(a.observed.valid && !v.ring.observation_lost && a.observed.dx==20);
    s_now+=VISION_RING_STEP_TIMEOUT_MS+1U;AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !strcmp(v.last_error,"RING_POS_TIMEOUT"));

    /* POS and LOST can be drained in one Poll; do not drive the lost sample. */
    start_fixture(&v,&a,config,RING_ALIGN_SINGLE);
    receive_position(&v,2U,0U,30,10);
    receive_frame(&v,3U,"LOST,RING,2");AppRingAlign_Poll(&a,s_now);
    assert(a.failed && s_chassis.mode==0U && !strcmp(v.last_error,"RING_TARGET_LOST"));

    for(fault=0U;fault<2U;++fault){
        start_fixture(&v,&a,config,RING_ALIGN_SINGLE);
        receive_position(&v,2U,0U,30,10);AppRingAlign_Poll(&a,s_now);
        assert(s_chassis.mode==1U && a.observed.valid);
        if(fault) v.tx_fault=1U;else v.rx_fault=1U;
        Vision_Poll(&v,++s_now);AppRingAlign_Poll(&a,s_now);
        assert(a.failed && !a.active && !a.observed.valid && s_chassis.mode==0U);
        assert(s_chassis.max_speed==.20f && s_chassis.max_omega==1.0f);
        assert(!strcmp(v.last_error,fault?"RING_TX_FAULT":"RING_RX_FAULT"));
    }

    start_fixture(&v,&a,config,RING_ALIGN_SINGLE);v.ring.good_count=3U;
    receive_position(&v,2U,0U,1,1);AppRingAlign_Poll(&a,s_now);
    assert(v.ring.state==VISION_RING_WAIT_IDLE);
    receive_frame(&v,3U,"ACK,ARRIVED,99");assert(!v.ring.arrived_ack);
    receive_frame(&v,4U,"IDLE");AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !a.succeeded && !strcmp(v.last_error,"RING_ARRIVED_UNCONFIRMED"));

    start_fixture(&v,&a,config,RING_ALIGN_SINGLE);v.ring.good_count=3U;
    receive_position(&v,2U,0U,1,1);AppRingAlign_Poll(&a,s_now);
    receive_frame(&v,3U,"ACK,ARRIVED,1");assert(v.ring.arrived_ack);
    s_now+=VISION_RING_STEP_TIMEOUT_MS+1U;AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !a.succeeded && !strcmp(v.last_error,"RING_IDLE_TIMEOUT"));
    puts("PASS: first acquisition budget, post-step timeout, matching LOST invalidates telemetry/recovery, POS+LOST cannot drive, RX/TX fault stops immediately, ARRIVED session+IDLE required, final idle bounded");
}

static void test_observe_and_track(const RingAlignConfig *config)
{
    VisionContext v; AppRingAlign a; unsigned i;
    RingAlignConfig invalid=*config;
    memset(&s_chassis,0,sizeof(s_chassis));
    s_chassis.max_speed=.20f;s_chassis.max_omega=1.0f;
    invalid.matrix_00=invalid.matrix_11=0.0f;
    Vision_Init(&v,tx_capture,test_stop,&s_chassis);v.ready=1U;
    AppRingAlign_Init(&a,&v,&s_chassis,&invalid);a.mode=RING_ALIGN_OBSERVE;
    s_now=1000U;assert(AppRingAlign_Start(&a,2U,s_now));
    receive_frame(&v,1U,"ACK,ALIGN,2,1");
    receive_frame(&v,2U,"POS,RING,1,20,30,180,150,1,0");
    receive_frame(&v,3U,"POS,RING,2,20,30,180,150,9,0");
    assert(v.ring.state==VISION_RING_WAIT_POS && !a.observed.valid);
    receive_position(&v,4U,0U,90,-50);AppRingAlign_Poll(&a,s_now);
    assert(a.observed.valid && a.observed.dx==90 && !a.calibration_valid);
    assert(s_chassis.mode==0U && v.ring.step_id==1U && a.correction_count==0U);
    assert(strstr(s_last_tx,"STEP_DONE,0,0"));
    AppRingAlign_Cancel(&a);assert(Vision_Cancel(&v));
    receive_frame(&v,5U,"ACK,IDLE");assert(v.phase==VISION_IDLE);

    Vision_Init(&v,tx_capture,test_stop,&s_chassis);v.ready=1U;
    AppRingAlign_Init(&a,&v,&s_chassis,config);a.mode=RING_ALIGN_TRACK;
    assert(AppRingAlign_Start(&a,2U,s_now));receive_frame(&v,1U,"ACK,ALIGN,2,1");
    for(i=0U;i<6U;++i){
        receive_position(&v,i+2U,i,1,-1);AppRingAlign_Poll(&a,s_now);
        assert(a.active && v.ring.state==VISION_RING_WAIT_POS);
        assert(strstr(s_last_tx,"ARRIVED")==0);
    }
    assert(v.ring.good_count==4U && a.correction_count==0U);
    receive_position(&v,8U,6U,20,0);AppRingAlign_Poll(&a,s_now);
    assert(v.ring.state==VISION_RING_MOVING && v.ring.good_count==0U);
    assert(a.correction_count==1U && a.total_corrections==1U && s_chassis.x_target<0.0f);
    assert(s_chassis.max_speed==config->max_speed_mps);
    s_chassis.target_reached=1U;AppRingAlign_Poll(&a,s_now);
    s_now+=VISION_RING_STABLE_MS;AppRingAlign_Poll(&a,s_now);
    assert(v.ring.state==VISION_RING_WAIT_POS);
    s_now+=VISION_RING_STEP_TIMEOUT_MS+1U;AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !a.active && s_chassis.mode==0U);
    assert(s_chassis.max_speed==.20f && s_chassis.max_omega==1.0f);
    /* A lost cancellation response must be retried without restarting motion. */
    assert(Vision_Cancel(&v));
    s_last_tx[0]=0;
    s_now+=1001U;Vision_Poll(&v,s_now);
    assert(strstr(s_last_tx,"CANCEL") && v.phase==VISION_WAIT_IDLE);
    receive_frame(&v,9U,"ACK,IDLE");assert(v.phase==VISION_IDLE);
    s_last_tx[0]=0;s_now+=1001U;Vision_Poll(&v,s_now);
    assert(!s_last_tx[0]);
    /* Legacy untagged position packets cannot poison a V4 ring session. */
    assert(AppRingAlign_Start(&a,2U,s_now));
    receive_frame(&v,10U,"ACK,ALIGN,2,2");
    receive_frame(&v,11U,"POS,RING,2,80,80,240,200");
    assert(!v.pos.valid && v.ring.state==VISION_RING_WAIT_POS);
    /* An unexpected camera IDLE is a failure, never a successful alignment. */
    receive_frame(&v,12U,"IDLE");AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !a.active && !a.succeeded);
    assert(!strcmp(v.last_error,"RING_UNEXPECTED_IDLE"));
    /* Exercise queue-full failure on the fourth stable observation. */
    assert(AppRingAlign_Start(&a,2U,s_now));
    receive_frame(&v,13U,"ACK,ALIGN,2,3");
    receive_frame(&v,14U,"POS,RING,2,1,1,161,121,3,0");
    a.mode=RING_ALIGN_SINGLE;v.ring.good_count=3U;
    v.tx=0;v.tx_head=VISION_TX_QUEUE_DEPTH-1U;v.tx_tail=0U;
    AppRingAlign_Poll(&a,s_now);
    assert(a.failed && !a.active && !a.succeeded);
    assert(!strcmp(v.last_error,"RING_ARRIVED_SEND"));
    puts("PASS: CANCEL retry/ACK recovery, V4 legacy isolation, unexpected IDLE failure, ARRIVED queue-full failure");
    puts("PASS: observe without calibration/motion, wrong target/session rejected, ACK IDLE recovery, continuous tracking/no ARRIVED, correction/steady count, stale position timeout and limit restore");
}

static void test_static_material(const RingAlignConfig *config)
{
    VisionContext v; AppRingAlign a;
    memset(&s_chassis,0,sizeof(s_chassis));
    s_chassis.max_speed=.20f;s_chassis.max_omega=1.0f;s_now=1000U;
    Vision_Init(&v,tx_capture,test_stop,&s_chassis);v.ready=1U;
    AppRingAlign_Init(&a,&v,&s_chassis,config);a.material=1U;
    assert(!AppRingAlign_Start(&a,7U,s_now));
    assert(AppRingAlign_Start(&a,6U,s_now));
    assert(strstr(s_last_tx,"ALIGN_MATERIAL,6,1"));
    receive_frame(&v,1U,"ACK,ALIGN,6,1");
    assert(v.ring.state==VISION_RING_WAIT_ACK);
    receive_frame(&v,2U,"ACK,ALIGN_MATERIAL,6,1");
    receive_frame(&v,3U,"ARRIVED,MATERIAL,0,0,0");
    assert(v.phase==VISION_RUNNING && v.ring.state==VISION_RING_WAIT_POS);
    receive_frame(&v,4U,"POS,RING,6,20,0,180,120,1,0");
    receive_frame(&v,5U,"POS,MATERIAL_STATIC,6,20,0,180,120,2,0");
    receive_frame(&v,6U,"POS,MATERIAL_STATIC,6,20,0,180,120,1,1");
    assert(v.ring.state==VISION_RING_WAIT_POS && s_chassis.mode==0U);
    receive_frame(&v,7U,"POS,MATERIAL_STATIC,6,20,0,180,120,1,0");
    AppRingAlign_Poll(&a,s_now);
    assert(v.ring.state==VISION_RING_MOVING && s_chassis.x_target<0);
    s_chassis.target_reached=1U;AppRingAlign_Poll(&a,s_now);
    s_now+=VISION_RING_STABLE_MS;AppRingAlign_Poll(&a,s_now);
    assert(strstr(s_last_tx,"STEP_DONE,0,1"));
    receive_frame(&v,8U,"LOST,MATERIAL_STATIC,6,2,1");
    assert(!v.ring.observation_lost);
    receive_frame(&v,9U,"LOST,MATERIAL_STATIC,6,1,1");
    AppRingAlign_Poll(&a,s_now);assert(!a.observed.valid);
    for (unsigned i=0;i<4U;++i) {
        char body[96];
        snprintf(body,sizeof(body),"POS,MATERIAL_STATIC,6,1,-1,161,119,1,%u",i+1U);
        receive_frame(&v,10U+i,body);AppRingAlign_Poll(&a,s_now);
    }
    assert(v.ring.state==VISION_RING_WAIT_IDLE);
    assert(strstr(s_last_tx,"ARRIVED,MATERIAL_STATIC,6,1,-1,1,4"));
    receive_frame(&v,14U,"ACK,ARRIVED,1");receive_frame(&v,15U,"IDLE");
    AppRingAlign_Poll(&a,s_now);assert(a.succeeded && !a.active);
    assert(s_chassis.max_speed==.20f);
    puts("PASS: static material shared controller, six colours, subject/session/step isolation, loss, stopped fresh step and confirmed arrival");
}

int main(void)
{
    const RingAlignConfig config = {
        100.0f, 0.0f, 0.0f, 100.0f, 1.0f, 0.10f, 0.003f,
        0.12f, 0.35f, 8.0f, 8.0f
    };
    AppRingAlign align;
    VisionContext vision;
    memset(&s_chassis, 0, sizeof(s_chassis));
    Vision_Init(&vision, tx_capture, 0, 0);
    vision.ready = 1U;
    AppRingAlign_Init(&align, &vision, &s_chassis, &config);
    assert(AppRingAlign_Start(&align, 2U, 0U));
    assert(strstr(s_last_tx, "ALIGN,2,1") != 0);
    s_now = 1U;
    receive_frame(&vision, 1U, "ACK,ALIGN,2,1");
    AppRingAlign_Poll(&align, s_now);
    assert(Vision_GetRingState(&vision) == VISION_RING_WAIT_POS);
    s_now = 2U;
    receive_position(&vision, 2U, 0U, 20, 0);
    AppRingAlign_Poll(&align, s_now);
    assert(Vision_GetRingState(&vision) == VISION_RING_MOVING);
    assert(s_chassis.mode == 1U && s_chassis.x_target < 0.0f);
    receive_position(&vision, 2U, 0U, 20, 0);
    assert(Vision_GetRingState(&vision) == VISION_RING_MOVING);
    s_chassis.target_reached = 1U;
    s_now = 300U;
    AppRingAlign_Poll(&align, s_now);
    s_now = 500U;
    AppRingAlign_Poll(&align, s_now);
    assert(strstr(s_last_tx, "STEP_DONE,0,1") != 0);
    assert(Vision_GetRingState(&vision) == VISION_RING_WAIT_POS);
    s_now = 600U;
    receive_position(&vision, 3U, 1U, 3, -2);
    AppRingAlign_Poll(&align, s_now);
    receive_position(&vision, 4U, 2U, 3, -2);
    AppRingAlign_Poll(&align, s_now);
    receive_position(&vision, 5U, 3U, 3, -2);
    AppRingAlign_Poll(&align, s_now);
    receive_position(&vision, 6U, 4U, 3, -2);
    AppRingAlign_Poll(&align, s_now);
    assert(Vision_GetRingState(&vision) == VISION_RING_WAIT_IDLE);
    receive_frame(&vision, 7U, "ACK,ARRIVED,1");
    receive_frame(&vision, 8U, "IDLE");
    AppRingAlign_Poll(&align, s_now);
    assert(Vision_RingSucceeded(&vision) && AppRingAlign_Succeeded(&align));
    puts("PASS: ring ACK/session, duplicate step rejection, calibrated move, stable STEP_DONE, ARRIVED/IDLE");
    test_observe_and_track(&config);
    test_feedback_and_deadlines(&config);
    test_static_material(&config);
    return 0;
}
