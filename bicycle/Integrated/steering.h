#ifndef INTEGRATED_STEERING_H
#define INTEGRATED_STEERING_H
#include "dm_protocol.h"
#include "inputs_math.h"

typedef enum {
    STEER_WAIT_CAN, STEER_CENTER, STEER_LEFT, STEER_RETURN,
    STEER_READY, STEER_PRIME, STEER_ENABLING, STEER_ACTIVE, STEER_STOPPING, STEER_FAULT
} SteerState;
typedef enum {
    FAULT_NONE, FAULT_INPUT, FAULT_FEEDBACK, FAULT_MOTOR, FAULT_BUS,
    FAULT_TIMING, FAULT_POSITION, FAULT_SPEED, FAULT_TORQUE,
    FAULT_TEMPERATURE, FAULT_TRACKING, FAULT_ENABLE, FAULT_NUMBER
} SteerFault;
typedef enum { ACTION_QUERY, ACTION_DISABLE, ACTION_NEUTRAL, ACTION_ENABLE, ACTION_TORQUE } SteerAction;
typedef struct {
    uint32_t now_ms, rx_ms, rx_seq;
    bool configured, rx_valid, bus_fault, k3, k4;
    InputsSample inputs;
    DmFeedback motor;
} SteerSample;
typedef struct {
    SteerAction action;
    float torque_nm;
} SteerCommand;
typedef struct {
    SteerState state;
    SteerFault fault;
    uint16_t zero_raw;
    int direction;
    bool initialized, filtered, key_latched;
    uint32_t last_ms, hold_ms, stable_ms, transition_ms, prime_seq, error_ms;
    float motor_zero, avg_motor, avg_raw_delta;
    uint16_t raw_base;
    float alpha_deg, k, theta_deg, formula_deg, target_deg, target_speed, actual_deg;
    uint32_t rejected_arms;
} Steering;

void steering_init(Steering *c);
SteerCommand steering_tick(Steering *c,const SteerSample *s);
void steering_fault(Steering *c,SteerFault fault);
const char *steering_state_name(SteerState s);
const char *steering_fault_name(SteerFault s);
#endif
