#ifndef STATE_TRANSITION_FUNCTION_H
#define STATE_TRANSITION_FUNCTION_H

#include "main_ekf.h"

void state_transition_function(const ekf_t *ekf, double *f);

#endif /* STATE_TRANSITION_FUNCTION_H */
