#include "state_transition_jacobian.h"

void state_transition_jacobian(const ekf_t *ekf, double *dfdx) {
    // Simple 1dof translation rocket model
    dfdx[0] = 1;
    dfdx[1] = ekf->time_step;
    dfdx[2] = 0;
    dfdx[3] = 1;
}
