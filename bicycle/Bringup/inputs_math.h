#ifndef BRINGUP_INPUTS_MATH_H
#define BRINGUP_INPUTS_MATH_H

#include <stdbool.h>
#include <stdint.h>

/* 保留已验证的车把零点、旋钮映射；这里的30度只是显示实验的软件限幅，
 * 尚未根据实物测得前轮的机械限位，不能直接当作允许的电机运动范围。
 */
#define INPUTS_ZERO_RAW 2875U
#define INPUTS_RAW_MAX 4095U
#define INPUTS_BETA_LIMIT_CDEG 3000

typedef struct {
    uint16_t handlebar_raw;
    uint16_t k_raw;
    uint16_t theta_raw;
    bool handlebar_valid; /* I2C读取成功且磁场状态有效 */
    bool k_valid;
    bool theta_valid;
} InputsSample;

typedef struct {
    bool valid;
    bool clamped;
    int32_t alpha_cdeg;       /* 百分之一度，左正右负 */
    int32_t k_milli;          /* 千分之一，例如500表示0.500 */
    int32_t theta_cdeg;
    int32_t beta_cdeg;        /* 原公式的计算结果 */
    int32_t beta_limited_cdeg;/* 单独保留限幅结果 */
} InputsResult;

/* sample/result必须指向有效对象。任一输入无效时清除结果并返回false；
 * 调用者必须检查返回值，不能把失败后的零值显示成有效目标。
 */
bool inputs_evaluate(const InputsSample *sample, InputsResult *result);
/* Explicit RAM calibration for integrated firmware; original lesson retains 2875. */
bool inputs_evaluate_at_zero(const InputsSample *sample, uint16_t zero_raw,
                            InputsResult *result);

#endif
