"""Compile the gateway and CAN TX entry points with host stubs, no ESP-IDF."""
import argparse
from pathlib import Path
import subprocess
import tempfile

MAIN = Path(__file__).resolve().parents[1] / "main"
PROTOCOL = MAIN.parents[1] / "STM32F407/Protocol"

STUBS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "mx_can_protocol.h"
#include "vcu_stm32_gateway.h"
#define HW_VCU_STM32_GATEWAY
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portTICK_PERIOD_MS 1
static uint32_t tick;
static uint32_t xTaskGetTickCount(void) { return tick; }
static char output[2048];
static void (*status)(int, const char **);
static void terminal_register_command_callback(const char *name, const char *help,
        const char *args, void (*cb)(int, const char **)) {
    (void)help; (void)args;
    if (!strcmp(name,"vcu_gc_status")) status=cb;
}
static int commands_printf(const char *fmt, ...) __attribute__((format(printf,1,2)));
static int commands_printf(const char *fmt, ...) {
    va_list ap;
    size_t used=strlen(output);
    va_start(ap,fmt);
    int length=vsnprintf(output+used,sizeof(output)-used,fmt,ap);
    va_end(ap);
    assert(length>=0 && used+(size_t)length+2<=sizeof(output));
    strcat(output,"\n");
    return length;
}
bool vcu_fault_log_receive(uint32_t id,const uint8_t *d,uint8_t n,bool ext,uint32_t now) {
    (void)id;(void)d;(void)n;(void)ext;(void)now;return false;
}
static bool comm_can_transmit_sid_checked(uint32_t id,const uint8_t *d,uint8_t n) {
    (void)id;(void)d;(void)n;assert(0);return false;
}
typedef struct { uint32_t identifier; uint8_t extd, data_length_code, data[8]; } twai_message_t;
static int init_done=1,can2_init_done=1,sends;
#define xSemaphoreTake(a,b) ((void)0)
#define xSemaphoreGive(a) ((void)0)
#define twai_transmit(m,t) ((void)(m),++sends)
#define twai_transmit_v2(h,m,t) twai_transmit(m,t)
'''

CASES = r'''
static void observe(uint32_t id, const uint8_t *d) {
    vcu_stm32_gateway_process_can_frame(id,d,8,true);
}
static void read_status(void) {
    const char *args[]={"vcu_gc_status"};
    output[0]=0; status(1,args);
}
int main(void) {
    uint8_t req[]={0x10,0xe0,0x2e,0x88,0x13,0,1,0xff};
    uint8_t one[]={0x71,0xf8,100,0,0x24,0x13,0xff,255};
    uint8_t two[]={0x1f,0xfe,65,70,0x7e,0x13,0x7c,0x2e};
    uint8_t three[]={96,0,0xdd,3,1,27,0x34,0x12};
    vcu_stm32_gateway_init(); assert(status);
    tick=UINT32_MAX-5U;
    vcu_stm32_gateway_process_can_frame(GC_INFO1_ID,one,8,false);
    observe(0x1801D0EFU,one);read_status();
    assert(strstr(output,"info1 never") && strstr(output,"request never"));
    observe(GC_REQUEST_ID,req);observe(GC_INFO1_ID,one);read_status();
    assert(strstr(output,"ENABLE gear=D rpm=0") && strstr(output,"LIFE=255 WAIT"));
    tick+=10;req[0]=0x12;req[3]++;req[5]=1;one[0]=0x72;one[7]=0;
    observe(GC_REQUEST_ID,req);observe(GC_INFO1_ID,one);read_status();
    assert(strstr(output,"SPEED_ZERO gear=D") && strstr(output,"MCU SPEED (2)"));
    assert(strstr(output,"LIFE=0 OK") && strstr(output,"limits 1 Nm 1 kW"));
    req[1]=0x7c;req[6]=2;observe(GC_REQUEST_ID,req);
    observe(GC_INFO2_ID,two);observe(GC_INFO3_ID,three);read_status();
    assert(strstr(output,"SPEED gear=R rpm=-100") && strstr(output,"actual=-100 rpm torque=-10 Nm"));
    assert(strstr(output,"bus=96 V -11 A faults=1 code=27"));
    req[0]=req[5]=req[6]=0;req[1]=0xe0;req[3]--;observe(GC_REQUEST_ID,req);
    one[7]=2;tick+=10;observe(GC_INFO1_ID,one);read_status();
    assert(strstr(output,"OFF gear=N") && strstr(output,"last active request SPEED age=10ms"));
    assert(strstr(output,"LIFE=2 GAP") && strstr(output,"jumps=1"));
    one[7]++;tick+=10;observe(GC_INFO1_ID,one);read_status();assert(strstr(output,"LIFE=3 OK"));
    for(int i=0;i<6;i++) { tick+=10;observe(GC_INFO1_ID,one); }
    read_status();assert(strstr(output,"TIMEOUT repeats=6") && strstr(output,"info2 STALE"));
    assert(!strstr(output,"actual=") && strstr(output,"bus=96 V"));
    tick+=301;read_status();assert(strstr(output,"info1 STALE") && strstr(output,"info3 STALE"));
    assert(!strstr(output,"LIFE=") && !strstr(output,"bus="));
    vcu_stm32_gateway_process_can_frame(GC_INFO1_ID,one,7,true);
    read_status();assert(strstr(output,"invalid DLC=7"));
    observe(GC_INFO1_ID,one);read_status();assert(strstr(output,"LIFE=3 WAIT"));
    comm_can_transmit_eid(GC_REQUEST_ID,req,8);
    comm_can2_transmit_eid(GC_REQUEST_ID,req,8);
    comm_can_transmit_eid(MX_CAN_COMMAND_ID,req,8);
    assert(!sends);
    comm_can_transmit_eid(0x123,req,8);comm_can2_transmit_eid(0x123,req,8);
    assert(sends==2);
    puts("PASS GreenControl gateway: passive status, feedback, LIFE, stale/DLC, TX guards");
}
'''


def run(cc):
    gateway = (MAIN / "vcu_stm32_gateway.c").read_text(encoding="utf-8")
    can = (MAIN / "comm_can.c").read_text(encoding="utf-8")
    tx = "".join(can[can.index(f"void {name}_transmit_eid("):
                     can.index(f"void {name}_transmit_sid(")] for name in ("comm_can", "comm_can2"))
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)
        (path / "freertos").mkdir()
        for header in ("freertos/FreeRTOS.h", "freertos/task.h", "comm_can.h", "commands.h", "terminal.h"):
            (path / header).touch()
        src, exe = path / "test.c", path / "test.exe"
        src.write_text(STUBS + gateway + "\n" + tx + CASES, encoding="utf-8")
        inputs = [MAIN / name for name in ("vcu_gateway_protocol.c", "vcu_k2_diag.c", "vcu_parking_observer.c")]
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", MAIN,
                        "-I", PROTOCOL / "Inc", src, *inputs, PROTOCOL / "Src/greencontrol.c",
                        "-o", exe], check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cc", default="gcc")
    run(parser.parse_args().cc)
