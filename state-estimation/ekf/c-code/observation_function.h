#ifndef OBSERVATION_FUNCTION_H
#define OBSERVATION_FUNCTION_H

#include "main_ekf.h"

void observation_function(const ekf_t *ekf, double *h);

#endif /* OBSERVATION_FUNCTION_H */
