#ifndef INTEGRATED_DM_PROTOCOL_H
#define INTEGRATED_DM_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DM_DISABLED=0, DM_ENABLED=1, DM_OVERVOLTAGE=8, DM_UNDERVOLTAGE=9,
    DM_OVERCURRENT=10, DM_MOS_HOT=11, DM_COIL_HOT=12,
    DM_COMM_LOST=13, DM_OVERLOAD=14
} DmStatus;
typedef struct {
    DmStatus status;
    float position, velocity, torque;
    uint8_t mos_c, coil_c;
} DmFeedback;

bool dm_feedback_decode(uint32_t id, bool extended, bool remote, uint8_t dlc,
                        const uint8_t data[8], DmFeedback *out);
/* Every motion frame uses Kp=Kd=0. Host closes the loop and bounds torque.
 * Position and velocity fields have no gain; arbitrary absolute zeros cannot
 * request a position jump. No generic high-gain command API is exposed. */
bool dm_torque_encode(float torque_nm, uint8_t out[8]);
void dm_enable_frame(uint8_t out[8]);
void dm_disable_frame(uint8_t out[8]);
void dm_query_frame(uint8_t out[8]);
void dm_register_read_frame(uint8_t rid, uint8_t out[8]);
void dm_timeout_write_frame(uint8_t out[8]);
bool dm_register_reply(const uint8_t data[8], uint8_t rid, uint32_t *bits);
#endif
