#ifndef RAMPING_GENERATOR_H
#define RAMPING_GENERATOR_H

typedef struct
{
    double signal_in;
    double signal_out;
    struct
    {
        double slope;
        double last_signal_out;
    } inner_v;

} ramping_generator_t;

void ramping_generator_init(ramping_generator_t *rg, double slope);
double ramping_generate(ramping_generator_t *rg, double signal_in, double p_gain, double n_gain);

#endif // RAMPING_GENERATOR_H
