#include "inputs_math.h"

_Static_assert(INPUTS_ZERO_RAW <= INPUTS_RAW_MAX, "zero must be a 12-bit code");

static int32_t handlebar_angle_cdeg(uint16_t raw, uint16_t zero_raw)
{
    int32_t delta = (int32_t)zero_raw - (int32_t)raw;
    if (delta > 2047) {
        delta -= 4096;
    } else if (delta < -2048) {
        delta += 4096;
    }
    /* 最短相对角，非多圈累计角；正负两侧均按绝对值四舍五入。 */
    return delta < 0 ? -((-delta * 36000 + 2048) / 4096)
                     : (delta * 36000 + 2048) / 4096;
}

static int32_t map_parameter(uint16_t raw, uint32_t limit)
{
    return (int32_t)(((uint32_t)raw * (2U * limit) + INPUTS_RAW_MAX / 2U)
                     / INPUTS_RAW_MAX) - (int32_t)limit;
}

bool inputs_evaluate(const InputsSample *sample, InputsResult *result)
{
    return inputs_evaluate_at_zero(sample, INPUTS_ZERO_RAW, result);
}

bool inputs_evaluate_at_zero(const InputsSample *sample, uint16_t zero_raw,
                            InputsResult *result)
{
    *result = (InputsResult){0};
    if (zero_raw > INPUTS_RAW_MAX || !sample->handlebar_valid || !sample->k_valid || !sample->theta_valid ||
        sample->handlebar_raw > INPUTS_RAW_MAX ||
        sample->k_raw > INPUTS_RAW_MAX || sample->theta_raw > INPUTS_RAW_MAX) {
        return false;
    }

    result->alpha_cdeg = handlebar_angle_cdeg(sample->handlebar_raw, zero_raw);
    result->k_milli = map_parameter(sample->k_raw, 1000U);
    result->theta_cdeg = map_parameter(sample->theta_raw, 3000U);

    /* beta = k * alpha + theta。
     * k存成千分数，因此乘完除1000，得到百分之一度。
     * 输入已经过范围检查，乘积绝对值最多18,000,000，不会溢出int32_t。
     */
    int32_t product = result->k_milli * result->alpha_cdeg;
    int32_t scaled = product < 0 ? -((-product + 500) / 1000)
                                 : (product + 500) / 1000;
    result->beta_cdeg = scaled + result->theta_cdeg;
    result->beta_limited_cdeg = result->beta_cdeg;
    if (result->beta_limited_cdeg > INPUTS_BETA_LIMIT_CDEG) {
        result->beta_limited_cdeg = INPUTS_BETA_LIMIT_CDEG;
    } else if (result->beta_limited_cdeg < -INPUTS_BETA_LIMIT_CDEG) {
        result->beta_limited_cdeg = -INPUTS_BETA_LIMIT_CDEG;
    }
    result->clamped = result->beta_limited_cdeg != result->beta_cdeg;
    result->valid = true;
    return true;
}
