// Host only. C++14 integration and offline checks for the two 600 V bench captures.
// No CAN device is opened. Do not copy the log's zero-limit values into drive policy.
#include "greencontrol.h"
#include "greencontrol_config.h"
#include "greencontrol_ramp.h"
#include <cassert>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#ifdef NDEBUG
#error Run the offline verifier with assertions enabled
#endif

static int le(const uint8_t *p)
{
    return p[0] + 256 * p[1];
}

static void vectors()
{
    uint8_t d[8];
    const uint8_t raw[] = {0x12,0xa8,0x2f,0x88,0x13,0,1,0};
    gc_command_t capture{GC_SPEED,true,200,0,0,GC_D};
    assert(gc_pack(&capture,d) && !std::memcmp(d,raw,8));
    const uint8_t limited[] = {0x12,0x44,0x2f,0x89,0x13,1,1,0};
    gc_command_t bench{GC_SPEED,true,100,1,1,GC_D};
    assert(gc_pack(&bench,d) && !std::memcmp(d,limited,8));
    const uint8_t braking[] = {0x10,2,59,66,0xe7,0x11,0xa6,0x2f};
    gc_feedback_t fb{};
    gc_unpack_2(braking,&fb);
    assert(fb.torque_nm == -417 && fb.speed_rpm == 198 && fb.motor_state == 2);
    assert(gc_next_rpm(0,100,1,1) == 1);
    assert(gc_next_rpm(-40,-20,3,2) == -38);
    assert(gc_next_rpm(45,46,3,2) == 46);
    assert(gc_next_rpm(50,-10,3,2) == 0);
    assert(gc_next_rpm(-50,0,3,2) == 0);
}

// Expected profile: D, speed enabled, no transmitted counter, no reported faults.
// This is a regression check for these captures, not a generic ASC parser.
static void verify(const char *path)
{
    std::ifstream file(path);
    assert(file);
    std::string line;
    unsigned counts[4]{};
    unsigned wraps = 0;
    gc_feedback_t fb{};
    while (std::getline(file,line)) {
        std::istringstream row(line);
        double time;
        unsigned bus, id, dlc;
        char ext, type;
        std::string dir;
        if (!(row >> time >> bus >> std::hex >> id >> ext >> dir >> type >> dlc)) continue;
        if (id!=GC_REQUEST_ID && id!=GC_INFO1_ID && id!=GC_INFO2_ID && id!=GC_INFO3_ID) continue;
        assert(bus==1 && (ext=='x' || ext=='X') && type=='d' && dlc==8);
        uint8_t d[8];
        for (auto &v : d) {
            unsigned b;
            assert((row >> b) && b<=255);
            v = static_cast<uint8_t>(b);
        }
        if (id == GC_REQUEST_ID) {
            assert(dir=="Tx");
            const int rpm = le(d+1)-12000;
            assert(rpm>=0 && rpm<=200 && rpm%50==0);
            gc_command_t cmd{GC_SPEED,true,static_cast<int16_t>(rpm),0,0,GC_D};
            uint8_t packed[8];
            assert(gc_pack(&cmd,packed) && !std::memcmp(d,packed,8));
            ++counts[0];
        } else if (id == GC_INFO1_ID) {
            const uint8_t prev = fb.life;
            gc_unpack_1(d,&fb);
            assert(dir=="Rx" && fb.controller_state==2 && !fb.fault_level && fb.life==d[7]);
            if (counts[1]) {
                assert(fb.life==static_cast<uint8_t>(prev+1));
                if (!fb.life) ++wraps;
            }
            ++counts[1];
        } else if (id == GC_INFO2_ID) {
            gc_unpack_2(d,&fb);
            assert(dir=="Rx" && fb.torque_nm==le(d+4)-5000 && fb.speed_rpm==le(d+6)-12000);
            ++counts[2];
        } else {
            gc_unpack_3(d,&fb);
            assert(dir=="Rx" && !fb.fault_count && !fb.fault_code);
            assert(fb.bus_v==le(d) && fb.bus_a==le(d+2)-1000);
            ++counts[3];
        }
    }
    assert(file.eof() && counts[0] && counts[1] && counts[2] && counts[3]);
    std::cout << path << " request/info1/info2/info3";
    for (auto count : counts) std::cout << " " << count;
    std::cout << " wraps " << wraps << "\n";
}

int main(int argc, char **argv)
{
    vectors();
    for (int i=1;i<argc;++i) verify(argv[i]);
    std::cout << "PASS GreenControl C++14 offline test\n";
}
