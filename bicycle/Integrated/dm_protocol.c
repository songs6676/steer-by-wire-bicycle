/* Protocol: DM-J4310-2EC V1.1 manual pp.6-9 and official-DM_CAN.py.
 * Standard DATA, DLC8; command ID1, feedback ID0, register ID0x7FF.
 * Motion bitfields are MSB first; register uint32/float values little endian.
 * No save-zero, calibration, clear-error or save-to-flash commands here. */
#include "dm_protocol.h"
#include "steer_config.h"
#include <math.h>
#include <string.h>

bool dm_feedback_decode(uint32_t id, bool extended, bool remote, uint8_t dlc,
                        const uint8_t d[8], DmFeedback *out)
{
    if (!d || !out || id!=DM_MASTER_ID || extended || remote || dlc!=8U ||
        (d[0]&15U)!=DM_CAN_ID) return false;
    /* Exclude parameter ACKs, which share MasterID with normal feedback. */
    if (d[0]==DM_CAN_ID && d[1]==0U &&
        (d[2]==0x33U || d[2]==0x55U || d[2]==0xAAU)) return false;
    unsigned state=d[0]>>4;
    if (state!=0U && state!=1U && (state<8U || state>14U)) return false;
    uint16_t p=((uint16_t)d[1]<<8)|d[2];
    uint16_t v=((uint16_t)d[3]<<4)|(d[4]>>4);
    uint16_t t=((uint16_t)(d[4]&15U)<<8)|d[5];
    *out=(DmFeedback){(DmStatus)state,
        (float)p*(2.0f*DM_P_MAX)/65535.0f-DM_P_MAX,
        (float)v*(2.0f*DM_V_MAX)/4095.0f-DM_V_MAX,
        (float)t*(2.0f*DM_T_MAX)/4095.0f-DM_T_MAX,d[6],d[7]};
    return true;
}

bool dm_torque_encode(float torque, uint8_t out[8])
{
    if (!out || !isfinite(torque) || fabsf(torque)>STEER_TORQUE_LIMIT_NM) return false;
    float code=(torque+DM_T_MAX)*4095.0f/(2.0f*DM_T_MAX);
    /* Round toward zero torque, except unavoidable half-LSB at zero. */
    uint16_t t=(uint16_t)(torque<0.0f ? ceilf(code) : floorf(code));
    const uint8_t neutral[8]={0x7F,0xFF,0x7F,0xF0,0,0,0,0};
    memcpy(out,neutral,8);
    out[6]=(uint8_t)(t>>8); out[7]=(uint8_t)t;
    return true;
}
static void special(uint8_t last,uint8_t out[8])
{ memset(out,0xFF,8);out[7]=last; }
void dm_enable_frame(uint8_t out[8]) { special(0xFC,out); }
void dm_disable_frame(uint8_t out[8]) { special(0xFD,out); }
void dm_query_frame(uint8_t out[8])
{ memset(out,0,8);out[0]=DM_CAN_ID;out[2]=0xCC; }
void dm_register_read_frame(uint8_t rid,uint8_t out[8])
{ memset(out,0,8);out[0]=DM_CAN_ID;out[2]=0x33;out[3]=rid; }
void dm_timeout_write_frame(uint8_t out[8])
{
    memset(out,0,8);out[0]=DM_CAN_ID;out[2]=0x55;out[3]=9;
    for(unsigned i=0;i<4;i++) out[4+i]=(uint8_t)(DM_TIMEOUT_COUNTS>>(8U*i));
}
bool dm_register_reply(const uint8_t d[8],uint8_t rid,uint32_t *bits)
{
    if (!d || !bits || d[0]!=DM_CAN_ID || d[1]!=0 || d[2]!=0x33 || d[3]!=rid) return false;
    *bits=(uint32_t)d[4]|((uint32_t)d[5]<<8)|((uint32_t)d[6]<<16)|((uint32_t)d[7]<<24);
    return true;
}
