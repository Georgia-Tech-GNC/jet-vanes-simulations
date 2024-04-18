#include "predict_state.h"

void predict_state(const ekf_t *ekf, double *x_next) {
    // Predict future state
    for (int i = 0; i < STATE_DIM; i++) {
        x_next[i] = ekf->f[i] + ekf->G[i] * ekf->u;
    }
}
