#ifndef STEER_CONFIG_H
#define STEER_CONFIG_H

/* Bench integration profile. These are NOT measured mechanical limits. */
#define STEER_PERIOD_MS          10U
#define STEER_RX_TIMEOUT_MS      40U
#define STEER_HOLD_MS            1500U
#define STEER_SETTLE_MS          500U
#define STEER_ACTIVE_MS          15000U
#define STEER_ENABLE_ACK_MS      100U
#define STEER_STOP_ACK_MS        100U
#define STEER_LIMIT_DEG          3.0f
#define STEER_ACTUAL_LIMIT_DEG   4.0f
#define STEER_RATE_DEG_S         15.0f /* Reference slew only; below speed-stop threshold. */
#define STEER_SPEED_STOP_RAD_S   0.35f
#define STEER_TORQUE_LIMIT_NM    0.8f
#define STEER_TORQUE_STOP_NM     1.0f
#define STEER_KP_NM_RAD          20.0f
#define STEER_KD_NM_RAD_S        1.0f
#define STEER_ERROR_DEG          2.0f
#define STEER_STALL_MS           600U
#define STEER_TEMP_STOP_C        60U
#define STEER_RAD_PER_DEG        0.017453292519943295f
#define STEER_FILTER_MS          100.0f
#define STEER_CENTER_TOL_DEG     1.0f
#define STEER_DIRECTION_MIN_DEG  2.0f
#define STEER_DIRECTION_MAX_DEG  15.0f
#define STEER_STILL_RAD_S        0.05f
#define STEER_I2C_TIMEOUT_MS     2U
#define STEER_CAN_REQUEST_MS     100U
#define STEER_CAN_TX_MS          20U
#define STEER_UART_REPORT_MS     20U

/* Actual motor parameters must be read back before enabling. */
#define DM_CAN_ID                1U
#define DM_MASTER_ID             0U
#define DM_REGISTER_ID           0x7FFU
#define DM_P_MAX                 12.5f
#define DM_V_MAX                 30.0f
#define DM_T_MAX                 10.0f
#define DM_TIMEOUT_COUNTS        2000U /* 50 us/count -> 100 ms, volatile RAM only */

#define AS5600_ADDR              (0x36U << 1)
#define AS5600_STATUS            0x0BU
#define AS5600_RAW               0x0CU
#define AS5600_MAGNET_OK_MASK    0x38U
#define AS5600_MAGNET_OK_VALUE   0x20U

#endif
