/* Host tests compile the SAME inputs_math.c that is linked into board_inputs. */
#include "../inputs_math.h"
#include <assert.h>
#include <stdio.h>

static InputsSample good_sample(uint16_t alpha, uint16_t k, uint16_t theta)
{
    return (InputsSample){alpha, k, theta, true, true, true};
}

static void golden_cases(void)
{
    static const struct {
        uint16_t raw_alpha, raw_k, raw_theta;
        int32_t alpha, k, theta, beta, limited;
        bool clamped;
    } cases[] = {
        /* Reference zero, actual observed values, sign and rounding. */
        {2875, 2048, 2048,      0,     0,     1,     1,     1, false},
        {2876,    0, 2047,     -9, -1000,    -1,     8,     8, false},
        {2875, 1931, 2057,      0,   -57,    14,    14,    14, false},
        {2875, 4088, 4089,      0,   997,  2991,  2991,  2991, false},
        {2875,    2,    2,      0,  -999, -2997, -2997, -2997, false},
        /* alpha=20.04, k=+/-0.5; zero k with +10 degree offset. */
        {2647, 3071, 2048,   2004,   500,     1,  1003,  1003, false},
        {2647, 1024, 2048,   2004,  -500,     1, -1001, -1001, false},
        {2647, 2048, 2730,   2004,     0,  1000,  1000,  1000, false},
        {2874, 3071, 2048,      9,   500,     1,     6,     6, false},
        {2876, 3071, 2048,     -9,   500,     1,    -4,    -4, false},
        /* Exact quarter turns, opposite angle, both clamp directions. */
        {1851, 4095,    0,   9000,  1000, -3000,  6000,  3000, true},
        {3899, 4095, 4095,  -9000,  1000,  3000, -6000, -3000, true},
        { 827,    0, 4095, -18000, -1000,  3000, 21000,  3000, true},
        { 828, 4095, 4095,  17991,  1000,  3000, 20991,  3000, true},
        {2875, 2048, 4095,      0,     0,  3000,  3000,  3000, false},
        {2875, 2048,    0,      0,     0, -3000, -3000, -3000, false},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        InputsSample sample = good_sample(cases[i].raw_alpha, cases[i].raw_k,
                                         cases[i].raw_theta);
        InputsResult result;
        assert(inputs_evaluate(&sample, &result));
        assert(result.valid);
        assert(result.alpha_cdeg == cases[i].alpha);
        assert(result.k_milli == cases[i].k);
        assert(result.theta_cdeg == cases[i].theta);
        assert(result.beta_cdeg == cases[i].beta);
        assert(result.beta_limited_cdeg == cases[i].limited);
        assert(result.clamped == cases[i].clamped);
    }
    puts("PASS: 16 known input/target cases, signed rounding and clamp boundaries");
}

static void range_and_continuity(void)
{
    InputsResult previous = {0};
    for (uint16_t raw = 0; raw <= INPUTS_RAW_MAX; ++raw) {
        InputsSample sample = good_sample(raw, raw, raw);
        InputsResult result;
        assert(inputs_evaluate(&sample, &result));
        assert(result.alpha_cdeg >= -18000 && result.alpha_cdeg < 18000);
        assert(result.k_milli >= -1000 && result.k_milli <= 1000);
        assert(result.theta_cdeg >= -3000 && result.theta_cdeg <= 3000);
        assert(result.beta_limited_cdeg >= -3000 && result.beta_limited_cdeg <= 3000);
        assert(result.clamped == (result.beta_cdeg < -3000 || result.beta_cdeg > 3000));
        if (raw != 0) {
            assert(result.k_milli >= previous.k_milli);
            assert(result.theta_cdeg >= previous.theta_cdeg);
            int32_t step = previous.alpha_cdeg - result.alpha_cdeg;
            if (step < 0) {
                step += 36000; /* Expected discontinuity at the opposite angle only. */
            }
            assert(step == 8 || step == 9);
        }
        previous = result;
    }
    InputsSample wrap = good_sample(0, 2048, 2048);
    InputsResult result;
    assert(inputs_evaluate(&wrap, &result));
    int32_t wrap_step = previous.alpha_cdeg - result.alpha_cdeg;
    assert(wrap_step == 8 || wrap_step == 9); /* 4095 -> 0 must not jump 360 degrees. */
    puts("PASS: all 4096 codes, parameter monotonicity, full-circle and 4095/0 continuity");
}

static void invalid_input_drops_previous_target(void)
{
    for (unsigned fault = 0; fault < 9; ++fault) {
        InputsSample sample = good_sample(2647, 3071, 2730);
        InputsResult result;
        assert(inputs_evaluate(&sample, &result));
        assert(result.beta_cdeg != 0);
        switch (fault) {
        case 0: sample.handlebar_valid = false; break; /* includes magnet/I2C fault */
        case 1: sample.k_valid = false; break;
        case 2: sample.theta_valid = false; break;
        case 3: sample.handlebar_raw = 4096; break;
        case 4: sample.k_raw = 4096; break;
        case 5: sample.theta_raw = 4096; break;
        case 6: sample.handlebar_raw = 65535; break;
        case 7: sample.k_raw = 65535; break;
        case 8: sample.theta_raw = 65535; break;
        }
        assert(!inputs_evaluate(&sample, &result));
        assert(!result.valid && !result.clamped);
        assert(result.alpha_cdeg == 0 && result.k_milli == 0 && result.theta_cdeg == 0);
        assert(result.beta_cdeg == 0 && result.beta_limited_cdeg == 0);
        /* A new valid frame recovers from the fault with newly calculated data. */
        sample = good_sample(2875, 2048, 2048);
        assert(inputs_evaluate(&sample, &result));
        assert(result.valid && result.beta_cdeg == 1);
    }
    puts("PASS: invalid flags/ranges discard previous targets; valid frames recover");
}

int main(void)
{
    golden_cases();
    range_and_continuity();
    invalid_input_drops_previous_target();
    puts("All inputs math tests passed.");
    return 0;
}
