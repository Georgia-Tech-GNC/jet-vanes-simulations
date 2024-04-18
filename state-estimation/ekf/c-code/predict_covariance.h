#ifndef PREDICT_COVARIANCE_H
#define PREDICT_COVARIANCE_H

#include "main_ekf.h"

void predict_covariance(const ekf_t *ekf, double *P_next);

#endif /* PREDICT_COVARIANCE_H */
