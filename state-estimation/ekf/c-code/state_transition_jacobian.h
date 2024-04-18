
#ifndef STATE_TRANSITION_JACOBIAN_H
#define STATE_TRANSITION_JACOBIAN_H

#include "main_ekf.h"

void state_transition_jacobian(const ekf_t *ekf, double *dfdx);

#endif /* STATE_TRANSITION_JACOBIAN_H */
