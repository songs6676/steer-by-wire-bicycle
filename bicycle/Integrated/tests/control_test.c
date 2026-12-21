/* Host regressions compile the same controller/protocol used by STM32.
 * Synthetic inputs and plant responses do not validate the physical bicycle. */
#include "steering.h"
#include "steer_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static SteerSample healthy(float p)
{
    SteerSample s={0};
    s.configured=true;s.rx_valid=true;
    s.inputs=(InputsSample){2875,3071,2048,true,true,true};
    s.motor=(DmFeedback){DM_DISABLED,p,0,0,25,25};
    return s;
}
static SteerCommand tick(Steering *c,SteerSample *s)
{
    s->now_ms+=STEER_PERIOD_MS;s->rx_ms=s->now_ms;++s->rx_seq;
    return steering_tick(c,s);
}
static void hold(Steering *c,SteerSample *s)
{
    s->k3=false;tick(c,s);s->k3=true;
    for(unsigned i=0;i<STEER_HOLD_MS/STEER_PERIOD_MS;i++)tick(c,s);
}
static void ready(Steering *c,SteerSample *s,int direction)
{
    steering_init(c);tick(c,s);assert(c->state==STEER_CENTER);
    hold(c,s);assert(c->state==STEER_LEFT);
    assert(fabsf(c->motor_zero-s->motor.position)<0.00001f);
    assert(c->zero_raw==s->inputs.handlebar_raw);
    s->motor.position+=direction*5*STEER_RAD_PER_DEG;
    hold(c,s);assert(c->state==STEER_RETURN);assert(c->direction==direction);
    s->motor.position=c->motor_zero;
    hold(c,s);assert(c->state==STEER_READY);
    s->k3=false;tick(c,s);
}
static void active(Steering *c,SteerSample *s,int direction)
{
    ready(c,s,direction);hold(c,s);assert(c->state==STEER_PRIME);
    SteerCommand out=tick(c,s);assert(out.action==ACTION_NEUTRAL);
    out=tick(c,s);assert(out.action==ACTION_ENABLE);assert(c->state==STEER_ENABLING);
    s->motor.status=DM_ENABLED;out=tick(c,s);
    assert(out.action==ACTION_NEUTRAL);assert(c->state==STEER_ACTIVE);
}
static float frame_torque(const uint8_t b[8])
{
    unsigned kp=((unsigned)(b[3]&15)<<8)|b[4];
    unsigned kd=((unsigned)b[5]<<4)|(b[6]>>4);
    assert(kp==0 && kd==0); /* Decoded wire gains, not host PD coefficients. */
    return (float)(((b[6]&15)<<8)|b[7])*20.0f/4095.0f-10.0f;
}
static void protocol(void)
{
    /* Captured actual motor feedback, 2026-09-10 19:54:34.989. */
    const uint8_t captured[]={0x01,0x9D,0x25,0x7F,0xF8,0x00,0x21,0x1F};
    DmFeedback m;
    assert(dm_feedback_decode(0,false,false,8,captured,&m));
    assert(m.status==DM_DISABLED && fabsf(m.position-2.8463798f)<0.00001f);
    assert(fabsf(m.velocity+0.0073260f)<0.00001f);
    assert(fabsf(m.torque-0.002442f)<0.00001f && m.mos_c==33 && m.coil_c==31);
    assert(!dm_feedback_decode(1,false,false,8,captured,&m));
    assert(!dm_feedback_decode(0,true,false,8,captured,&m));
    assert(!dm_feedback_decode(0,false,true,8,captured,&m));
    for(unsigned dlc=0;dlc<16;dlc++)if(dlc!=8)
        assert(!dm_feedback_decode(0,false,false,(uint8_t)dlc,captured,&m));
    uint8_t b[8];memcpy(b,captured,8);b[0]=0x02;
    assert(!dm_feedback_decode(0,false,false,8,b,&m));b[0]=0x21;
    assert(!dm_feedback_decode(0,false,false,8,b,&m));
    for(unsigned status=8;status<=14;status++) {
        b[0]=(uint8_t)(status*16+1);assert(dm_feedback_decode(0,false,false,8,b,&m));
        assert((unsigned)m.status==status);
    }
    dm_register_read_frame(9,b);b[4]=0xD0;b[5]=7;
    uint32_t bits=0;assert(dm_register_reply(b,9,&bits) && bits==2000);
    assert(!dm_register_reply(b,8,&bits));
    assert(!dm_feedback_decode(0,false,false,8,b,&m));
    dm_timeout_write_frame(b);assert(b[2]==0x55 && b[3]==9 && b[4]==0xD0 && b[5]==7);
    const uint8_t neutral[]={0x7F,0xFF,0x7F,0xF0,0,0,7,0xFF};
    assert(dm_torque_encode(0,b));assert(memcmp(neutral,b,8)==0);
    assert(!dm_torque_encode(NAN,b));assert(!dm_torque_encode(INFINITY,b));
    assert(!dm_torque_encode(0.801f,b));assert(!dm_torque_encode(-0.801f,b));
    for(int i=-8000;i<=8000;i++) {
        float t=i/10000.0f;assert(dm_torque_encode(t,b));float wire=frame_torque(b);
        assert(fabsf(wire)<=STEER_TORQUE_LIMIT_NM);
        assert(fabsf(wire-t)<0.004886f);
        assert(fabsf(wire)<=fmaxf(fabsf(t),0.002443f)+0.000002f);
    }
    dm_disable_frame(b);for(unsigned i=0;i<7;i++)assert(b[i]==255);assert(b[7]==0xFD);
    dm_enable_frame(b);assert(b[7]==0xFC);
    puts("PASS protocol: captured feedback, malformed frames, register replies, 16001 bounded torque encodings");
}
static void startup_and_calibration(void)
{
    Steering c;SteerSample s=healthy(2.8463798f);steering_init(&c);s.configured=false;s.k3=true;
    for(unsigned i=0;i<1000;i++)assert(tick(&c,&s).action==ACTION_DISABLE);
    s.configured=true;
    for(unsigned i=0;i<300;i++)assert(tick(&c,&s).action==ACTION_QUERY);
    assert(c.state==STEER_CENTER); /* Held key cannot calibrate on startup. */
    s.inputs.handlebar_raw=0;hold(&c,&s);assert(c.state==STEER_LEFT && c.zero_raw==0);
    hold(&c,&s);assert(c.state==STEER_LEFT); /* No manual displacement, no direction. */
    s.motor.position=c.motor_zero+20*STEER_RAD_PER_DEG;hold(&c,&s);assert(c.state==STEER_LEFT);
    s.motor.position=c.motor_zero+5*STEER_RAD_PER_DEG;hold(&c,&s);assert(c.state==STEER_RETURN);
    hold(&c,&s);assert(c.state==STEER_RETURN); /* Must return to centre. */
    s.motor.position=c.motor_zero;hold(&c,&s);assert(c.state==STEER_READY);
    s.inputs.theta_raw=4095;hold(&c,&s);assert(c.state==STEER_READY && c.rejected_arms==1);
    for(int sign=-1;sign<=1;sign+=2) {
        s=healthy(2.8463798f);active(&c,&s,sign);
        SteerCommand out=tick(&c,&s);
        /* ADC midpoint rounds theta to +0.01deg; without the old ramp this
         * small command appears immediately, but absolute motor p adds none. */
        assert(fabsf(out.torque_nm-sign*STEER_KP_NM_RAD*c.formula_deg*STEER_RAD_PER_DEG)<0.000001f);
        assert(fabsf(out.torque_nm)<0.005f);
        uint8_t frame[8];assert(dm_torque_encode(out.torque_nm,frame));
        assert(fabsf(frame_torque(frame))<0.005f); /* Nonzero absolute p never chases 0. */
        assert(fabsf(c.actual_deg)<0.0001f);
        s.inputs.handlebar_raw=2864; /* Small left turn produces torque matching measured sign. */
        for(unsigned i=0;i<80;i++)out=tick(&c,&s);
        assert(out.action==ACTION_TORQUE && out.torque_nm*sign>0);
    }
    s=healthy(-2.4f);s.now_ms=UINT32_MAX-100;ready(&c,&s,-1); /* Millisecond rollover. */
    assert(c.state==STEER_READY);
    InputsResult result;InputsSample in={4095,3071,2048,true,true,true};
    assert(inputs_evaluate_at_zero(&in,0,&result) && result.alpha_cdeg==9);
    in.handlebar_raw=0;assert(inputs_evaluate_at_zero(&in,4095,&result) && result.alpha_cdeg==-9);
    assert(!inputs_evaluate_at_zero(&in,4096,&result));
    puts("PASS startup: no auto-enable, held-key lock, centre/direction/return, zero wrap, both motor polarities");
}
static void stop_and_faults(void)
{
    Steering base;SteerSample original=healthy(2.8463798f);active(&base,&original,1);
    for(unsigned which=0;which<14;which++) {
        Steering c=base;SteerSample s=original;SteerFault expected=FAULT_NONE;
        switch(which) {
        case 0:s.inputs.handlebar_valid=false;expected=FAULT_INPUT;break;
        case 1:s.inputs.k_valid=false;expected=FAULT_INPUT;break;
        case 2:s.inputs.theta_raw=4096;expected=FAULT_INPUT;break;
        case 3:s.rx_valid=false;expected=FAULT_FEEDBACK;break;
        case 4:s.configured=false;expected=FAULT_BUS;break;
        case 5:s.bus_fault=true;expected=FAULT_BUS;break;
        case 6:s.motor.position=NAN;expected=FAULT_NUMBER;break;
        case 7:s.motor.position+=5*STEER_RAD_PER_DEG;expected=FAULT_POSITION;break;
        case 8:s.motor.velocity=.36f;expected=FAULT_SPEED;break;
        case 9:s.motor.torque=1.01f;expected=FAULT_TORQUE;break;
        case 10:s.motor.coil_c=61;expected=FAULT_TEMPERATURE;break;
        case 11:s.motor.status=DM_OVERCURRENT;expected=FAULT_MOTOR;break;
        case 12:s.motor.status=DM_DISABLED;expected=FAULT_ENABLE;break;
        case 13:s.now_ms+=21;expected=FAULT_TIMING;break;
        }
        assert(tick(&c,&s).action==ACTION_DISABLE && c.state==STEER_FAULT && c.fault==expected);
        s=original;assert(tick(&c,&s).action==ACTION_DISABLE && c.fault==expected);
        s.k4=true;assert(tick(&c,&s).action==ACTION_DISABLE && c.state==STEER_WAIT_CAN && c.direction==0);
    }
    Steering c=base;SteerSample s=original;
    s.now_ms+=10;s.rx_ms=s.now_ms-41;
    assert(steering_tick(&c,&s).action==ACTION_DISABLE && c.fault==FAULT_FEEDBACK);
    c=base;s=original;s.k3=false;
    assert(tick(&c,&s).action==ACTION_DISABLE && c.state==STEER_STOPPING);
    assert(tick(&c,&s).action==ACTION_DISABLE && c.state==STEER_STOPPING); /* ACK in flight. */
    s.motor.status=DM_DISABLED;tick(&c,&s);assert(c.state==STEER_READY);
    c=base;s=original;s.k3=false;
    for(unsigned i=0;i<12;i++)tick(&c,&s);
    assert(c.state==STEER_FAULT && c.fault==FAULT_ENABLE); /* Stop never acknowledged. */
    s=healthy(2.8f);ready(&c,&s,1);s.motor.status=DM_ENABLED;
    assert(tick(&c,&s).action==ACTION_DISABLE && c.fault==FAULT_ENABLE);
    s=healthy(2.8f);ready(&c,&s,1);hold(&c,&s);tick(&c,&s);tick(&c,&s);
    assert(c.state==STEER_ENABLING);
    for(unsigned i=0;i<11;i++)tick(&c,&s);
    assert(c.state==STEER_FAULT && c.fault==FAULT_ENABLE);
    puts("PASS faults: invalid inputs, CAN age/bus, NaN, bounds, enable/stop ACK, fault latch, release and reset");
}
static void limits_and_plant(void)
{
    Steering c;SteerSample s=healthy(2.8463798f);active(&c,&s,1);
    s.inputs.theta_raw=4095;float prev=c.target_deg;bool ended=false;
    for(unsigned i=0;i<1600;i++) {
        /* Ideal following response isolates software setpoint constraints. */
        s.motor.position=c.motor_zero+c.target_deg*STEER_RAD_PER_DEG;
        s.motor.velocity=c.target_speed*STEER_RAD_PER_DEG;
        SteerCommand out=tick(&c,&s);
        if(out.action==ACTION_DISABLE) {assert(c.state==STEER_STOPPING);ended=true;break;}
        assert(c.state==STEER_ACTIVE && out.action==ACTION_TORQUE);
        assert(fabsf(c.target_deg)<=3.00001f);
        assert(fabsf(c.target_deg-prev)<=STEER_RATE_DEG_S*0.01f+0.00001f);
        assert(fabsf(c.target_speed)*STEER_RAD_PER_DEG<STEER_SPEED_STOP_RAD_S);
        assert(fabsf(out.torque_nm)<=.8f);
        prev=c.target_deg;
        if(i==600)s.inputs.theta_raw=0; /* Full-scale reversal. */
    }
    assert(ended);s.motor.status=DM_DISABLED;tick(&c,&s);
    for(unsigned i=0;i<300;i++)assert(tick(&c,&s).action==ACTION_QUERY);
    assert(c.state==STEER_READY); /* Held key does not restart expired window. */
    s=healthy(2.8463798f);active(&c,&s,1);s.inputs.theta_raw=4095;
    for(unsigned i=0;i<600 && c.state!=STEER_FAULT;i++) {
        SteerCommand out=tick(&c,&s);
        assert(fabsf(out.torque_nm)<=.8f); /* Wheel locked: no gain escalation. */
    }
    assert(c.state==STEER_FAULT && c.fault==FAULT_TRACKING);
    /* Toy damped inertia, both signs. This is a software exercise, not identification. */
    for(int sign=-1;sign<=1;sign+=2) {
        s=healthy(2.8463798f);active(&c,&s,sign);s.inputs.theta_raw=2116; /* about +1 degree */
        float velocity=0;
        for(unsigned i=0;i<700;i++) {
            SteerCommand out=tick(&c,&s);assert(c.state==STEER_ACTIVE && out.action==ACTION_TORQUE);
            velocity+=(out.torque_nm-0.3f*velocity)/0.1f*0.01f;
            s.motor.position+=velocity*0.01f;s.motor.velocity=velocity;s.motor.torque=out.torque_nm;
        }
        assert(c.actual_deg>0.8f && c.actual_deg<1.2f);
    }
    puts("PASS motion limits: full-scale reversal, finite-time target rate, torque cap, stall, run window, toy plant");
}
static void reference_latency(void)
{
    Steering c;SteerSample s=healthy(2.8463798f);active(&c,&s,1);
    /* Handlebar-only step: knobs fixed. This exercises the actual input path.
     * Ideal feedback isolates beta -> ref; these are NOT wheel response times. */
    s.inputs.handlebar_raw=2805;
    const float thresholds[]={.50f,.90f,.95f,.99f};
    unsigned times[4]={0};unsigned settled=0;
    for(unsigned i=1;i<=100;i++) {
        s.motor.position=c.motor_zero+c.target_deg*STEER_RAD_PER_DEG;
        s.motor.velocity=c.target_speed*STEER_RAD_PER_DEG;
        SteerCommand out=tick(&c,&s);assert(out.action==ACTION_TORQUE);
        for(unsigned j=0;j<4;j++)
            if(!times[j] && c.target_deg>=STEER_LIMIT_DEG*thresholds[j]-0.00001f)
                times[j]=i*STEER_PERIOD_MS;
        if(fabsf(c.target_deg-STEER_LIMIT_DEG)<0.00001f){settled=i*STEER_PERIOD_MS;break;}
    }
    assert(times[1]<=180 && settled<=200);
    printf("PASS reference step 0->3deg: 50/90/95/99%%=%u/%u/%u/%u ms, settled=%u ms (ideal feedback only)\n",
           times[0],times[1],times[2],times[3],settled);
    /* Reversal must change reference direction on the first input sample. */
    float before=c.target_deg;s.inputs.handlebar_raw=2945;
    s.motor.position=c.motor_zero+c.target_deg*STEER_RAD_PER_DEG;s.motor.velocity=0;
    assert(tick(&c,&s).action==ACTION_TORQUE);
    assert(c.target_deg<before && c.target_speed<0);
    /* Small handlebar changes inside one slew step have no artificial tail. */
    s=healthy(2.8463798f);active(&c,&s,1);s.inputs.handlebar_raw=2874;
    assert(tick(&c,&s).action==ACTION_TORQUE);
    assert(fabsf(c.target_deg-c.formula_deg)<0.000001f);
    puts("PASS immediate small step and first-tick reversal; speed protection unchanged");
}
int main(void)
{
    protocol();startup_and_calibration();stop_and_faults();limits_and_plant();reference_latency();
    puts("ALL INTEGRATED CONTROLLER TESTS PASSED (no hardware connected)");return 0;
}
