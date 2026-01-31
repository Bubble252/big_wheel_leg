#include "lpf.h"
#include "string.h"
// k (0,1)
void lpf_init(lpf_t *lpf, double k)
{
    memset(lpf, 0, sizeof(lpf_t));
    lpf->inner_v.k = k;
}
double lpf_generate(lpf_t *lpf, double signal_in)
{
    lpf->signal_in = signal_in;
    lpf->signal_out = lpf->inner_v.k * signal_in + (1 - lpf->inner_v.k) * lpf->inner_v.last_signal_out;
    lpf->inner_v.last_signal_out = lpf->signal_out;
    return lpf->signal_out;
}
