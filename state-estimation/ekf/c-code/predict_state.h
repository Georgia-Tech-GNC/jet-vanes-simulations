#ifndef PREDICT_STATE_H
#define PREDICT_STATE_H

#include "main_ekf.h"

void predict_state(const ekf_t *ekf, double *x_next);

#endif /* PREDICT_STATE_H */
