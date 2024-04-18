#include "update_state.h"

void update_state(ekf_t *ekf) {
    double *x_n = ekf->x_prev;
    double *K_n = ekf->K_n;
    double *z = ekf->z;
    double *h = ekf->h;

    for (int i = 0; i < STATE_DIM; i++) {
        x_n[i] = x_n[i] + K_n[i] * (z[i] - h[i]);
    }
}
