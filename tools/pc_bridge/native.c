/* Flat, fixed-width ABI around the same controller used on the STM32. */
#include "steering.h"
#include "steer_config.h"
static Steering c;
static bool first;
void bridge_reset(void) { steering_init(&c);first=true; }
void bridge_step(const uint32_t *u,const float *m,int32_t *o,float *v)
{
    SteerSample s={0};
    s.now_ms=u[0];s.rx_ms=u[1];s.rx_seq=u[2];s.configured=u[3]!=0;
    s.k3=u[4]!=0;s.k4=u[5]!=0;
    s.inputs=(InputsSample){(uint16_t)u[6],(uint16_t)u[7],(uint16_t)u[8],
                            (u[9]&1)!=0,(u[9]&2)!=0,(u[9]&4)!=0};
    s.rx_valid=u[13]!=0;s.bus_fault=u[14]!=0;
    s.motor=(DmFeedback){(DmStatus)u[10],m[0],m[1],m[2],(uint8_t)u[11],(uint8_t)u[12]};
    if(first){c.key_latched=s.k3;first=false;}
    SteerCommand cmd=steering_tick(&c,&s);
    o[0]=cmd.action;o[1]=c.state;o[2]=c.fault;o[3]=c.zero_raw;o[4]=c.direction;
    v[0]=c.alpha_deg;v[1]=c.k;v[2]=c.theta_deg;v[3]=c.formula_deg;
    v[4]=c.target_deg;v[5]=c.actual_deg;v[6]=cmd.torque_nm;
}
int bridge_decode(const uint8_t *d,uint32_t *u,float *v)
{
    DmFeedback f;
    if(!dm_feedback_decode(DM_MASTER_ID,false,false,8,d,&f))return 0;
    u[0]=f.status;u[1]=f.mos_c;u[2]=f.coil_c;
    v[0]=f.position;v[1]=f.velocity;v[2]=f.torque;return 1;
}
void bridge_settings(uint32_t *u,float *f)
{
    u[0]=STEER_PERIOD_MS;u[1]=STEER_RX_TIMEOUT_MS;u[2]=DM_TIMEOUT_COUNTS;
    u[3]=STEER_ENABLE_ACK_MS;u[4]=STEER_STOP_ACK_MS;
    f[0]=DM_P_MAX;f[1]=DM_V_MAX;f[2]=DM_T_MAX;f[3]=STEER_TORQUE_LIMIT_NM;
}
int bridge_preview(uint32_t a,uint32_t k,uint32_t t,uint32_t flags,float *f)
{
    InputsSample s={(uint16_t)a,(uint16_t)k,(uint16_t)t,(flags&1)!=0,(flags&2)!=0,(flags&4)!=0};
    InputsResult r;if(!inputs_evaluate(&s,&r))return 0;
    f[0]=r.alpha_cdeg/100.0f;f[1]=r.k_milli/1000.0f;
    f[2]=r.theta_cdeg/100.0f;f[3]=r.beta_cdeg/100.0f;return 1;
}
