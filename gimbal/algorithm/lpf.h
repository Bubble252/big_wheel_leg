#ifndef LPF_H
#define LPF_H

typedef struct
{
    double signal_in;
    double signal_out;
    struct
    {
        double k;
        double last_signal_out;
    } inner_v;
} lpf_t;

void lpf_init(lpf_t *lpf, double k);
double lpf_generate(lpf_t *lpf, double signal_in);

#endif // LPF_H
