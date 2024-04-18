#include "predict_covariance.h"

void predict_covariance(const ekf_t *ekf, double *P_next) {
    // Temporary variables for matrix operations
    double *temp1 = (double *)malloc(ekf->nx * ekf->nx * sizeof(double));
    double *temp2 = (double *)malloc(ekf->nx * ekf->nx * sizeof(double));
    
    // Compute ekf.dfdx * ekf.P_n
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            temp1[i * ekf->nx + j] = 0.0;
            for (int k = 0; k < ekf->nx; k++) {
                temp1[i * ekf->nx + j] += ekf->dfdx[i * ekf->nx + k] * ekf->P_n[k * ekf->nx + j];
            }
        }
    }
    
    // Compute ekf.dfdx' and store it in temp2
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            temp2[i * ekf->nx + j] = ekf->dfdx[j * ekf->nx + i];
        }
    }
    
    // Compute P_next = ekf.dfdx * ekf.P_n * ekf.dfdx' + ekf.Q
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            P_next[i * ekf->nx + j] = 0.0;
            for (int k = 0; k < ekf->nx; k++) {
                P_next[i * ekf->nx + j] += temp1[i * ekf->nx + k] * temp2[k * ekf->nx + j];
            }
            P_next[i * ekf->nx + j] += ekf->Q[i * ekf->nx + j];
        }
    }

    free(temp1);
    free(temp2);
}
