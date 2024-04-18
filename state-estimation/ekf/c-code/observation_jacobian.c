#include "observation_jacobian.h"

void observation_jacobian(const ekf_t *ekf, double *dhdx) {
    // Observation Jacobian calculation
    dhdx[0] = 1;
    dhdx[1] = 0;
}
