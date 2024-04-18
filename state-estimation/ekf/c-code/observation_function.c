#include "observation_function.h"

void observation_function(const ekf_t *ekf, double *h) {
    double h1 = ekf->x_n[0];
    h[0] = h1;
}