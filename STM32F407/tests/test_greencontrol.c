/* Host only. Test the actual defaults as well as explicit overrides. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "can.h"
#include "vcu_app.h"
#include "vcu_drive_runtime.h"
#include "vcu_gateway_protocol.h"

CAN_TypeDef hw[2];
test_dwt_t test_dwt;
test_debug_t test_debug;
uint32_t SystemCoreClock = 168000000U;
static uint32_t now, pending, pins, filters, attempts[2];
static uint8_t tx[2][8], rx[8], life[2], level, code, fault_bus, frozen;
static CAN_RxHeaderTypeDef header;
static bool received;
static int override_state = -1;
static vcu_crsf_uart_state_t rc;
static int fail_bus = -1, no_txok = -1, stuck = -1;
static const uint8_t off[] = {0, 0xe0, 0x2e, 0x88, 0x13, 0, 0, 0};

void Error_Handler(void) { assert(0); }
void HAL_GPIO_Init(int bank, GPIO_InitTypeDef *gpio) {
    assert(bank == GPIOB && gpio->Alternate == 9);
    pins |= gpio->Pin;
}
int HAL_CAN_Init(CAN_HandleTypeDef *h) {
    assert(h->Init.Prescaler == 6 && h->Init.TimeSeg1 == 11 && h->Init.TimeSeg2 == 2);
    HAL_CAN_MspInit(h);
    return HAL_OK;
}
uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_CAN_GetState(const CAN_HandleTypeDef *h) { (void)h; return 2; }
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *h) { return h->ErrorCode; }
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *h,uint32_t mask) {
    if (pending && h->Instance == hw + stuck && mask) { now++; return 1; }
    return 0;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *h) { (void)h; return 3; }
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,const CAN_TxHeaderTypeDef *t,
                         uint8_t *data,uint32_t *box) {
    int i = (int)(h->Instance - hw);
    *box = CAN_TX_MAILBOX0;
    h->Instance->TSR = CAN_TSR_TXOK0;
    if (t->IDE == CAN_ID_STD) { assert(i == 0); return HAL_OK; }
    assert(t->ExtId == 0x0cff0103U && t->DLC == 8 && t->RTR == CAN_RTR_DATA);
    assert((data[6] & 0xf0U) == 0 && data[7] == 0 && (data[0] & 0xc0U) == 0U);
    if (data[0] != 0) {
        int rpm = (int)data[1] + 256 * data[2] - 12000;
        assert(data[0] == 0x10 || data[0] == 0x12);
        assert(data[6] == 1 || data[6] == 2);
        assert(!rpm || data[6] == (rpm > 0 ? 1 : 2));
        assert(rpm >= -GC_MAX_RPM && rpm <= GC_MAX_RPM);
        if (data[0] == 0x10) {
            assert(!rpm && data[3] + 256 * data[4] == 5000 && !data[5]);
        } else {
            assert(data[3] + 256 * data[4] == GC_LIMIT_NM + 5000);
            assert(data[5] == GC_LIMIT_KW);
        }
    } else {
        assert(!memcmp(data, off, 8));
    }
    ++attempts[i];
    if (fail_bus == i) return HAL_ERROR;
    if (no_txok == i) h->Instance->TSR = 0U;
    if (stuck == i) pending = 1;
    memcpy(tx[i], data, 8);
    return HAL_OK;
}
void mock_write_reg(volatile uint32_t *reg, uint32_t value) {
    assert(stuck >= 0 && reg == &hw[stuck].TSR && value == CAN_TSR_ABRQ0);
    pending = 0;
}
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,const CAN_FilterTypeDef *f) {
    assert(f->SlaveStartFilterBank == 14 && f->FilterBank == (h->Instance == CAN1 ? 0U : 14U));
    filters |= 1U << f->FilterBank;
    return HAL_OK;
}
int HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h;return HAL_OK; }
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h,uint32_t m) { (void)h;(void)m;return HAL_OK; }
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *h,uint32_t f) {
    (void)h;(void)f;return received;
}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t f,CAN_RxHeaderTypeDef *r,uint8_t *data) {
    (void)h;(void)f;*r=header;memcpy(data,rx,8);received=false;return HAL_OK;
}
int HAL_CAN_ResetError(CAN_HandleTypeDef *h) { h->ErrorCode=0;return HAL_OK; }
void HAL_CAN_IRQHandler(CAN_HandleTypeDef *h) { (void)h; }
void HAL_NVIC_DisableIRQ(int i) { (void)i; }
void HAL_NVIC_ClearPendingIRQ(int i) { (void)i; }
void HAL_NVIC_EnableIRQ(int i) { (void)i; }
void HAL_NVIC_SetPriority(int i,uint32_t p,uint32_t s) { (void)i;assert(p==6 && !s); }
bool vcu_crsf_uart_init(void) { return true; }
void vcu_crsf_uart_step(uint32_t t) { (void)t; }
bool vcu_crsf_uart_get_state(uint32_t t,vcu_crsf_uart_state_t *out) {
    *out=rc;out->last_valid_frame_ms=t;return true;
}

static void receive(CAN_HandleTypeDef *h,uint32_t id,const uint8_t *d) {
    header.ExtId=id;header.DLC=8;header.IDE=CAN_ID_EXT;header.RTR=CAN_RTR_DATA;
    memcpy(rx,d,8);received=true;
    HAL_CAN_RxFifo0MsgPendingCallback(h);
    assert(!received);
}
static void feedback(CAN_HandleTypeDef *h,unsigned i,unsigned mask) {
    uint8_t one[]={0x70,0xf8,100,0,0x24,0x13,0xff,life[i]};
    uint8_t two[]={0x1f,0xfe,65,70,0x7e,0x13,0xe0,0x2e};
    uint8_t three[]={96,0,0xdd,0x03,0,0,0x34,0x12};
    /* Simulate the MCU reporting the previously transmitted command. */
    if (i==0 && override_state>=0) one[0]|=(uint8_t)override_state;
    else if (tx[i][0]==0x10) one[0]|=1;
    else if (tx[i][0]==0x12) one[0]|=2;
    if (i==fault_bus) { one[1]|=level; three[5]=code; }
    if (mask&1U) {
        receive(h,0x18ff11f0U,one);
        if (!(frozen&(1U<<i))) ++life[i];
    }
    if (mask&2U) receive(h,0x18ff12f0U,two);
    if (mask&4U) receive(h,0x18ff13f0U,three);
}
static void tick(unsigned mask1,unsigned mask2) {
    now+=10;
    feedback(&hcan1,0,mask1);
#if !GC_SINGLE_BENCH
    feedback(&hcan2,1,mask2);
#else
    (void)mask2;
#endif
    vcu_app_step(now);
}
static void stopped(void) {
    assert(!gc_sent_vehicle_rpm(0) && !gc_sent_vehicle_rpm(1));
    assert(!memcmp(tx[0],off,8));
    if (GC_SINGLE_BENCH) assert(!attempts[1]);
    else assert(!memcmp(tx[1],off,8));
}
static void check_zero_stage(gc_speed_stage_t stage) {
    unsigned i;
    vcu_drive_runtime_state_t state;
    assert(gc_speed_stage() == stage);
    assert(vcu_drive_runtime_get_state(&state));
    assert(!state.latest_left_target && !state.latest_right_target);
    for (i=0; i<VCU_ACTIVE_MOTORS; ++i) {
        const bool positive = rc.channels[2] > 992;
        const bool forward = i == 0 && !GC_SINGLE_BENCH ? !positive : positive;
        assert(tx[i][0] == (stage == GC_ENABLE_REQUESTED ? 0x10 : 0x12));
        assert(tx[i][6] == (forward ? 1 : 2));
        assert(tx[i][1] == 0xe0 && tx[i][2] == 0x2e);
    }
}
static void finish_start(void) {
    const uint32_t first = attempts[0];
    check_zero_stage(GC_ENABLE_REQUESTED);
    tick(7,7);
    check_zero_stage(GC_ENABLED_ZERO);
    tick(7,7);
    assert(attempts[0] == first+2 && gc_speed_stage() == GC_TRACKING);
    assert(tx[0][0]==0x12);
    const int first_rpm = GC_ACCEL_STEP_RPM < GC_MAX_RPM ? GC_ACCEL_STEP_RPM : GC_MAX_RPM;
    assert(gc_sent_vehicle_rpm(0)==(rc.channels[2]>992 ? first_rpm : -first_rpm));
}
static void check_ramp(int direction) {
    vcu_drive_runtime_state_t state;
    int expected = 0;
    while (expected < GC_MAX_RPM) {
        if (expected) tick(7,7);
        expected += GC_ACCEL_STEP_RPM;
        if (expected > GC_MAX_RPM) expected = GC_MAX_RPM;
        assert(vcu_drive_runtime_get_state(&state));
        assert(state.latest_left_target == direction * expected);
        assert(state.latest_right_target == (GC_SINGLE_BENCH ? 0 : direction * expected));
        assert(tx[0][1]+256*tx[0][2] == 12000 + direction*GC_CAN1_SIGN*expected);
        if (!GC_SINGLE_BENCH)
            assert(tx[1][1]+256*tx[1][2] == 12000 + direction*expected);
    }
}
static void recover(void) {
    rc.channels[2]=992;rc.channels[0]=992;
    tick(7,7);tick(7,7);stopped();
    rc.channels[2]=1811;tick(7,7);
    finish_start();
}
static void codec(void) {
    uint8_t d[8];
    gc_command_t c={GC_OFF,true,0,0,0,GC_D};
    const uint8_t enable[]={0x10,0xe0,0x2e,0x88,0x13,0,1,0};
    const uint8_t reverse[]={0x12,0x7c,0x2e,0x89,0x13,1,2,0};
    assert(gc_pack(&c,d) && !memcmp(d,enable,8));
    c.gear=GC_N;assert(!gc_pack(&c,d));
    c.gear=GC_D;c.rpm=-100;assert(!gc_pack(&c,d));
    c.mode=GC_SPEED;c.torque_nm=1;c.power_kw=1;
    assert(!gc_pack(&c,d));
    c.gear=GC_R;
    assert(gc_pack(&c,d) && !memcmp(d,reverse,8));
    c.rpm=100;assert(!gc_pack(&c,d));
    c.rpm=0;c.enable=false;assert(!gc_pack(&c,d));
    c.enable=true;c.gear=GC_D;c.mode=GC_TORQUE;c.rpm=500;c.torque_nm=-10;
    assert(gc_pack(&c,d) && d[0]==0x11 && d[1]==0xd4 && d[2]==0x30 &&
           d[3]==0x7e && d[4]==0x13 && d[6]==1 && d[7]==0);
    c.torque_nm=-5001;assert(!gc_pack(&c,d));
    c.torque_nm=0;c.rpm=-12001;assert(!gc_pack(&c,d));
}

int main(void) {
    unsigned i;
    vcu_motor_can_state_t motors;
    vcu_drive_runtime_state_t state;
    const gc_feedback_t *f=&motors.controller[0].gc;
    vcu_can_port_frame_t bad={.id=GC_INFO1_ID,.extended_id=true,.data_length=7,.bus=1};
    codec();
    now=UINT32_MAX-25U;
    MX_CAN1_Init();
    assert(vcu_app_init());
    assert(filters==(GC_SINGLE_BENCH ? 1U : 0x4001U));
    assert(pins==(0x300U | (GC_SINGLE_BENCH ? 0 : (3U<<GC_CAN2_RX_PIN))));
    assert(vcu_motor_can_process_frame(&bad,now));
    bad.data_length=8;bad.remote_frame=true;assert(!vcu_motor_can_process_frame(&bad,now));
    bad.remote_frame=false;bad.extended_id=false;assert(!vcu_motor_can_process_frame(&bad,now));
    bad.extended_id=true;bad.id=0x18ff1303;assert(!vcu_motor_can_process_frame(&bad,now));
    vcu_drive_runtime_request_run(5,0);
    assert(vcu_drive_runtime_control_period_ms()==10);
    rc.link_ok=true;rc.valid_frame_count=1;
    rc.channels[6]=1811;rc.channels[7]=992;rc.channels[2]=1811;rc.channels[0]=992;
    vcu_app_step(now);
    now+=5;vcu_app_step(now);assert(attempts[0]==1);now+=5;
    life[0]=255;life[1]=23;
    tick(7,7);stopped();
    tick(7,7);stopped();
    assert(vcu_motor_can_get_state(&motors));
    assert(motors.controller[0].has_status && f->life==0 && f->major==3 && f->minor==1);
    assert(f->upper_nm==100 && f->lower_nm==-100 && f->torque_nm==-10 && f->bus_a==-11);
    assert(f->bus_v==96 && f->resolver_tenths==0x1234 && f->motor_temperature_c==25);
    assert(f->controller_temperature_c==30 && f->speed_rpm==0);
    if (!GC_SINGLE_BENCH) assert(motors.controller[1].gc.life==24);
    rc.channels[2]=992;tick(7,7);stopped();
    rc.channels[2]=1811;tick(7,7);
    if (!GC_CONFIGURED) {
        stopped();assert(!vcu_motor_can_send_targets(1,1,true));
        puts("PASS unconfigured OFF only, wire codec, independent RX, wrap and cadence");
        return 0;
    }
    finish_start();
    check_ramp(1);
    if (GC_SINGLE_BENCH) {
        assert(tx[0][1]+256*tx[0][2]==12000+GC_MAX_RPM);
        if (GC_MAX_RPM == 100 && GC_LIMIT_NM == 1 && GC_LIMIT_KW == 1) {
            const uint8_t full[]={0x12,0x44,0x2f,0x89,0x13,1,1,0};
            assert(!memcmp(tx[0],full,8));
        }
        /* A lower nonzero target decelerates. Neutral bypasses the ramp. */
        rc.channels[2]=1417;
        tick(7,7);
        assert(vcu_drive_runtime_get_state(&state));
        assert(state.latest_left_base_target==GC_MAX_RPM/2);
        assert(state.latest_left_target == (GC_MAX_RPM-GC_DECEL_STEP_RPM > GC_MAX_RPM/2 ?
                                           GC_MAX_RPM-GC_DECEL_STEP_RPM : GC_MAX_RPM/2));
        for (i=GC_MAX_RPM/GC_DECEL_STEP_RPM;i>0;--i) tick(7,7);
        assert(gc_sent_vehicle_rpm(0)==GC_MAX_RPM/2);
        rc.channels[0]=1811;rc.channels[2]=992;tick(7,7);stopped();
        rc.channels[2]=172;tick(7,7);finish_start();check_ramp(-1);
        assert(tx[0][1]+256*tx[0][2]==12000-GC_MAX_RPM);
        rc.channels[0]=992;
        /* Direct R-to-D and reversal while still enabling. */
        rc.channels[2]=1811;tick(7,7);stopped();
        tick(7,7);check_zero_stage(GC_ENABLE_REQUESTED);
        rc.channels[2]=172;tick(7,7);stopped();
        tick(7,7);finish_start();
        rc.channels[2]=1811;tick(7,7);stopped();
        tick(7,7);finish_start();
    } else {
        assert(tx[0][1]+256*tx[0][2]==12000-GC_MAX_RPM);
        assert(tx[1][1]+256*tx[1][2]==12000+GC_MAX_RPM);
        rc.channels[0]=1811;tick(7,7);tick(7,7);
        assert(vcu_drive_runtime_get_state(&state));
        assert(state.latest_left_base_target==0 && state.latest_right_base_target==GC_MAX_RPM);
        assert(!memcmp(tx[0],off,8) && tx[1][6]==1);
        rc.channels[0]=992;
        for(i=0;i<6;++i) tick(7,0);
        stopped();tick(7,7);tick(7,7);stopped();
        recover();
    }
    rc.channels[5]=1811;tick(7,7);stopped();rc.channels[5]=992;tick(7,7);stopped();
    /* TXOK alone does not prove that the MCU has enabled or entered speed mode. */
    rc.channels[2]=992;tick(7,7);stopped();
    override_state=0;rc.channels[2]=1811;tick(7,7);tick(7,7);
    check_zero_stage(GC_ENABLE_REQUESTED);
    override_state=1;tick(6,7);check_zero_stage(GC_ENABLE_REQUESTED);
    tick(7,7);tick(7,7);check_zero_stage(GC_ENABLED_ZERO);
    override_state=4;tick(7,7);assert(gc_speed_stage()==GC_TRACKING);
    override_state=0;tick(7,7);stopped();
    assert(vcu_drive_runtime_get_state(&state) && state.reason==VCU_DRIVE_REASON_MOTOR_FAULT);
    rc.channels[2]=992;tick(7,7);rc.channels[2]=1811;tick(7,7);
    for(i=0;i<GC_STAGE_TIMEOUT_MS/10U;++i) tick(7,7);
    check_zero_stage(GC_ENABLE_REQUESTED);
    tick(7,7);stopped();
    assert(vcu_drive_runtime_get_state(&state) && state.reason==VCU_DRIVE_REASON_MOTOR_TIMEOUT);
    override_state=-1;tick(7,7);stopped();
    /* Drop the request between steps. Reapplying must always restart from enable. */
    rc.channels[2]=992; tick(7,7); stopped();
    rc.channels[2]=1811; tick(7,7); check_zero_stage(GC_ENABLE_REQUESTED);
    rc.channels[2]=992; tick(7,7); stopped();
    rc.channels[2]=1811; tick(7,7); check_zero_stage(GC_ENABLE_REQUESTED);
    tick(7,7); check_zero_stage(GC_ENABLED_ZERO);
    rc.channels[5]=1811; tick(7,7); stopped(); rc.channels[5]=992;
    tick(7,7); stopped();
    rc.channels[2]=992; tick(7,7); stopped();
    no_txok=GC_SINGLE_BENCH?0:1;
    rc.channels[2]=1811; tick(7,7); stopped();
    no_txok=-1; tick(7,7); stopped();
    assert(gc_speed_stage()==GC_STOPPED);
    recover();rc.channels[6]=992;tick(7,7);stopped();rc.channels[6]=1811;
    recover();rc.link_ok=false;tick(7,7);stopped();rc.link_ok=true;
    recover();fault_bus=GC_SINGLE_BENCH ? 0 : 1;level=1;tick(7,7);stopped();level=0;
    recover();code=27;tick(7,7);stopped();code=0;
    recover();code=89;tick(7,7);stopped();code=0;
    /* An isolated missed LIFE recovers. Repeated jumps never refresh. */
    recover();++life[0];tick(7,7);assert(gc_speed_stage()==GC_TRACKING);
    tick(7,7);assert(gc_speed_stage()==GC_TRACKING);
    for(i=0;i<6;++i) { ++life[0];tick(7,7); }
    stopped();
    recover();frozen=1;for(i=0;i<7;++i) tick(7,7);stopped();frozen=0;
    recover();for(i=0;i<6;++i) tick(5,7);stopped();
    recover();for(i=0;i<31;++i) tick(3,7);stopped();
    recover();rc.channels[7]=172;tick(7,7);stopped();rc.channels[7]=992;
    recover();now+=31;vcu_app_step(now);stopped();
    assert(vcu_drive_runtime_get_state(&state) && state.reason==VCU_DRIVE_REASON_SCHEDULE_OVERRUN);
    recover();no_txok=GC_SINGLE_BENCH?0:1;tick(7,7);stopped();no_txok=-1;
    assert(vcu_drive_runtime_get_state(&state) && state.reason==VCU_DRIVE_REASON_CAN_TX_FAILURE);
    recover();stuck=0;tick(7,7);assert(!pending);stopped();stuck=-1;
    recover();fail_bus=0;tick(7,7);if(!GC_SINGLE_BENCH) assert(!memcmp(off,tx[1],8));
    fail_bus=-1;tick(7,7);stopped();
    recover();vcu_drive_runtime_request_stop();vcu_drive_runtime_request_reset();
    tick(7,7);tick(7,7);stopped();
    assert(vcu_drive_runtime_get_state(&state) && !state.requested_run);
    puts("PASS speed, feedback loss, fault, arm, brake, reset, TXOK and abort");
}
