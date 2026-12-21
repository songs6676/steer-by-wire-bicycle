#include "steering.h"
#include "steer_config.h"
#include <math.h>
#include <string.h>

static float clip(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }
static SteerCommand command(SteerAction a,float t) { return (SteerCommand){a,t}; }
static bool driving(SteerState s)
{ return s==STEER_PRIME || s==STEER_ENABLING || s==STEER_ACTIVE; }
static int raw_delta(uint16_t a,uint16_t b)
{ int d=(int)a-(int)b; if(d>2047)d-=4096; if(d<-2048)d+=4096; return d; }
void steering_init(Steering *c)
{ memset(c,0,sizeof(*c));c->state=STEER_WAIT_CAN;c->zero_raw=INPUTS_ZERO_RAW; }
void steering_fault(Steering *c,SteerFault f)
{
    if(c->state!=STEER_FAULT)c->fault=f;
    c->state=STEER_FAULT;c->target_speed=0;c->error_ms=0;
    c->hold_ms=0;c->key_latched=true;
}
static SteerCommand fail(Steering *c,SteerFault f)
{ steering_fault(c,f);return command(ACTION_DISABLE,0); }

SteerCommand steering_tick(Steering *c,const SteerSample *s)
{
    uint32_t dt=c->initialized ? s->now_ms-c->last_ms : STEER_PERIOD_MS;
    c->last_ms=s->now_ms;c->initialized=true;
    if(s->k4) { steering_init(c);c->key_latched=true;return command(ACTION_DISABLE,0); }
    if(c->state==STEER_FAULT)return command(ACTION_DISABLE,0);
    if(dt==0 || dt>2U*STEER_PERIOD_MS)return fail(c,FAULT_TIMING);
    if(driving(c->state) && !s->k3) {
        c->state=STEER_STOPPING;c->transition_ms=s->now_ms;
        c->target_speed=0;c->hold_ms=0;c->key_latched=false;
        return command(ACTION_DISABLE,0);
    }
    bool event=false;
    if(!s->k3) { c->hold_ms=0;c->key_latched=false; }
    else if(!c->key_latched) {
        c->hold_ms+=dt;
        if(c->hold_ms>=STEER_HOLD_MS) { event=true;c->key_latched=true; }
    }
    InputsResult in;
    bool input_ok=inputs_evaluate_at_zero(&s->inputs,c->zero_raw,&in);
    if(input_ok) {
        float k=(float)in.k_milli/1000.0f,theta=(float)in.theta_cdeg/100.0f;
        c->alpha_deg=(float)in.alpha_cdeg/100.0f;
        if(!c->filtered){c->k=k;c->theta_deg=theta;c->filtered=true;}
        float weight=(float)dt/((float)dt+STEER_FILTER_MS);
        c->k+=weight*(k-c->k);c->theta_deg+=weight*(theta-c->theta_deg);
        c->formula_deg=c->k*c->alpha_deg+c->theta_deg;
    } else if(c->state!=STEER_WAIT_CAN && c->state!=STEER_CENTER) return fail(c,FAULT_INPUT);
    if(!s->configured) {
        if(c->state!=STEER_WAIT_CAN)return fail(c,FAULT_BUS);
        return command(ACTION_DISABLE,0);
    }
    if(s->bus_fault)return fail(c,FAULT_BUS);
    if(!s->rx_valid || s->now_ms-s->rx_ms>STEER_RX_TIMEOUT_MS)return fail(c,FAULT_FEEDBACK);
    const DmFeedback *m=&s->motor;
    if(!isfinite(m->position)||!isfinite(m->velocity)||!isfinite(m->torque)||fabsf(m->position)>12.4f)
        return fail(c,FAULT_NUMBER);
    if(m->status!=DM_DISABLED && m->status!=DM_ENABLED)return fail(c,FAULT_MOTOR);
    if(m->mos_c>STEER_TEMP_STOP_C || m->coil_c>STEER_TEMP_STOP_C)return fail(c,FAULT_TEMPERATURE);
    if(c->state==STEER_STOPPING) {
        if(m->status==DM_DISABLED) { c->state=STEER_READY;return command(ACTION_QUERY,0); }
        if(s->now_ms-c->transition_ms>STEER_STOP_ACK_MS)return fail(c,FAULT_ENABLE);
        return command(ACTION_DISABLE,0);
    }
    if(!driving(c->state) && m->status==DM_ENABLED)return fail(c,FAULT_ENABLE);
    if(c->state==STEER_WAIT_CAN) { c->state=STEER_CENTER;c->key_latched=s->k3;c->hold_ms=0; }
    bool still=fabsf(m->velocity)<=STEER_STILL_RAD_S;
    if(c->state==STEER_CENTER) {
        if(!input_ok || !still) c->stable_ms=0;
        else {
            if(c->stable_ms==0){c->avg_motor=m->position;c->raw_base=s->inputs.handlebar_raw;c->avg_raw_delta=0;}
            float rd=(float)raw_delta(s->inputs.handlebar_raw,c->raw_base);
            if(fabsf(m->position-c->avg_motor)>0.25f*STEER_RAD_PER_DEG || fabsf(rd-c->avg_raw_delta)>4.0f)
                c->stable_ms=0;
            else {
                c->stable_ms+=dt;
                c->avg_motor+=0.1f*(m->position-c->avg_motor);
                c->avg_raw_delta+=0.1f*(rd-c->avg_raw_delta);
            }
        }
        if(event && c->stable_ms>=STEER_SETTLE_MS) {
            c->motor_zero=c->avg_motor;
            c->zero_raw=(uint16_t)(((int)c->raw_base+(int)lroundf(c->avg_raw_delta)+4096)%4096);
            c->state=STEER_LEFT;c->filtered=false;
        }
        return command(ACTION_QUERY,0);
    }
    float delta=(m->position-c->motor_zero)/STEER_RAD_PER_DEG;
    if(c->state==STEER_LEFT) {
        if(event && still && fabsf(delta)>=STEER_DIRECTION_MIN_DEG && fabsf(delta)<=STEER_DIRECTION_MAX_DEG) {
            c->direction=delta>0 ? 1 : -1;c->state=STEER_RETURN;
        }
        return command(ACTION_QUERY,0);
    }
    c->actual_deg=(float)c->direction*delta;
    if(c->state==STEER_RETURN) {
        if(event && still && fabsf(delta)<=STEER_CENTER_TOL_DEG)c->state=STEER_READY;
        return command(ACTION_QUERY,0);
    }
    if(c->state==STEER_READY) {
        c->target_deg=c->actual_deg;c->target_speed=0;c->error_ms=0;
        if(event) {
            if(c->direction==0 || !still || fabsf(delta)>STEER_CENTER_TOL_DEG ||
               fabsf(c->formula_deg)>STEER_CENTER_TOL_DEG) ++c->rejected_arms;
            else { c->state=STEER_PRIME;c->transition_ms=s->now_ms;c->prime_seq=s->rx_seq; }
        }
        return command(ACTION_QUERY,0);
    }
    if(!input_ok)return fail(c,FAULT_INPUT);
    if(fabsf(c->actual_deg)>STEER_ACTUAL_LIMIT_DEG)return fail(c,FAULT_POSITION);
    if(fabsf(m->velocity)>STEER_SPEED_STOP_RAD_S)return fail(c,FAULT_SPEED);
    if(fabsf(m->torque)>STEER_TORQUE_STOP_NM)return fail(c,FAULT_TORQUE);
    if(c->state==STEER_PRIME) {
        if(m->status!=DM_DISABLED)return fail(c,FAULT_ENABLE);
        if(s->now_ms-c->transition_ms>STEER_ENABLE_ACK_MS)return fail(c,FAULT_ENABLE);
        if(s->rx_seq!=c->prime_seq && s->now_ms-c->transition_ms>=2U*STEER_PERIOD_MS) {
            c->state=STEER_ENABLING;c->transition_ms=s->now_ms;
            return command(ACTION_ENABLE,0);
        }
        return command(ACTION_NEUTRAL,0);
    }
    if(c->state==STEER_ENABLING) {
        if(m->status==DM_ENABLED){c->state=STEER_ACTIVE;c->transition_ms=s->now_ms;c->target_deg=c->actual_deg;}
        else if(s->now_ms-c->transition_ms>STEER_ENABLE_ACK_MS)return fail(c,FAULT_ENABLE);
        return command(ACTION_NEUTRAL,0);
    }
    if(c->state!=STEER_ACTIVE || m->status!=DM_ENABLED)return fail(c,FAULT_ENABLE);
    if(s->now_ms-c->transition_ms>=STEER_ACTIVE_MS) {
        c->state=STEER_STOPPING;c->transition_ms=s->now_ms;
        c->target_speed=0;return command(ACTION_DISABLE,0);
    }
    if(!isfinite(c->formula_deg)||!isfinite(c->target_deg)||!isfinite(c->target_speed))return fail(c,FAULT_NUMBER);
    float seconds=(float)dt/1000.0f;
    float goal=clip(c->formula_deg,-STEER_LIMIT_DEG,STEER_LIMIT_DEG);
    float error=goal-c->target_deg;
    /* Finite-time slew: small changes pass in this tick, larger changes use
     * the bounded rate. No exponential tail or acceleration state to unwind
     * after a reversal. This limits the reference, not physical motor speed. */
    float step=clip(error,-STEER_RATE_DEG_S*seconds,STEER_RATE_DEG_S*seconds);
    c->target_deg=clip(c->target_deg+step,-STEER_LIMIT_DEG,STEER_LIMIT_DEG);
    c->target_speed=step/seconds;
    float following=c->target_deg-c->actual_deg;
    c->error_ms=fabsf(following)>STEER_ERROR_DEG ? c->error_ms+dt : 0;
    if(c->error_ms>=STEER_STALL_MS)return fail(c,FAULT_TRACKING);
    float torque=(float)c->direction*STEER_KP_NM_RAD*following*STEER_RAD_PER_DEG-STEER_KD_NM_RAD_S*m->velocity;
    if(!isfinite(torque))return fail(c,FAULT_NUMBER);
    return command(ACTION_TORQUE,clip(torque,-STEER_TORQUE_LIMIT_NM,STEER_TORQUE_LIMIT_NM));
}
const char *steering_state_name(SteerState s)
{
    static const char *const names[]={"WAIT_CAN","CENTER","MANUAL_LEFT","RETURN_CENTER","READY","PRIME","ENABLING","ACTIVE","STOPPING","FAULT"};
    return (unsigned)s<sizeof(names)/sizeof(names[0]) ? names[s] : "UNKNOWN";
}
const char *steering_fault_name(SteerFault s)
{
    static const char *const names[]={"NONE","INPUT","FEEDBACK","MOTOR","BUS","TIMING","POSITION","SPEED","TORQUE","TEMPERATURE","TRACKING","ENABLE","NUMBER"};
    return (unsigned)s<sizeof(names)/sizeof(names[0]) ? names[s] : "UNKNOWN";
}
