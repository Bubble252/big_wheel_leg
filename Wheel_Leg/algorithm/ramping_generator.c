#include "ramping_generator.h"
#include "string.h"
// slope 斜坡信号（离散）每次最大绝对值增量
void ramping_generator_init(ramping_generator_t *rg, double slope)
{
    memset(rg, 0, sizeof(ramping_generator_t));
    rg->inner_v.slope = slope;
}
// return signal_out
double ramping_generate(ramping_generator_t *rg, double signal_in, double p_gain, double n_gain)
{
    rg->signal_in = signal_in;
    if ((signal_in - rg->inner_v.last_signal_out) > (rg->inner_v.slope * p_gain))
        rg->signal_out = rg->inner_v.last_signal_out + rg->inner_v.slope * p_gain;
    else if ((signal_in - rg->inner_v.last_signal_out) < -(rg->inner_v.slope * n_gain))
        rg->signal_out = rg->inner_v.last_signal_out - rg->inner_v.slope * n_gain;
    else
        rg->signal_out = signal_in;
    rg->inner_v.last_signal_out = rg->signal_out;
    return rg->signal_out;
}
