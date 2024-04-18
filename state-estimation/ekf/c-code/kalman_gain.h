#ifndef KALMAN_GAIN_H
#define KALMAN_GAIN_H

#include "ekf.h"

void kalman_gain(const ekf_t *ekf, double *K_n);

#endif /* KALMAN_GAIN_H */
