#ifndef OBSERVATION_JACOBIAN_H
#define OBSERVATION_JACOBIAN_H

#include "main_ekf.h"

void observation_jacobian(const ekf_t *ekf, double *dhdx);

#endif /* OBSERVATION_JACOBIAN_H */
