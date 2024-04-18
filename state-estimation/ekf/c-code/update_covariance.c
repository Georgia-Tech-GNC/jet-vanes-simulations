#include "update_covariance.h"
#include <stdlib.h> 
#include <string.h> 

void update_covariance(ekf_t *ekf) {
    // Temporary variables for matrix operations
    double *P_n_temp = (double *)malloc(ekf->nx * ekf->nx * sizeof(double));
    double *temp1 = (double *)malloc(ekf->nx * ekf->nx * sizeof(double));
    double *temp2 = (double *)malloc(ekf->nx * ekf->nx * sizeof(double));
    
    // Compute (eye(ekf.nx) - ekf.K_n * ekf.dhdx)
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            temp1[i * ekf->nx + j] = (i == j) ? 1.0 : 0.0;
            for (int k = 0; k < ekf->nx; k++) {
                temp1[i * ekf->nx + j] -= ekf->K_n[i * ekf->nx + k] * ekf->dhdx[k * ekf->nx + j];
            }
        }
    }
    
    // Compute (eye(ekf.nx) - ekf.K_n * ekf.dhdx)' and store it in temp2
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            temp2[i * ekf->nx + j] = temp1[j * ekf->nx + i];
        }
    }
    
    // Compute P_n_temp = (eye(ekf.nx) - ekf.K_n * ekf.dhdx) * ekf.P_prev
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            P_n_temp[i * ekf->nx + j] = 0.0;
            for (int k = 0; k < ekf->nx; k++) {
                P_n_temp[i * ekf->nx + j] += temp1[i * ekf->nx + k] * ekf->P_prev[k * ekf->nx + j];
            }
        }
    }
    
    // Compute P_n_temp = (eye(ekf.nx) - ekf.K_n * ekf.dhdx) * ekf.P_prev * (eye(ekf.nx) - ekf.K_n * ekf.dhdx)'
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            ekf->P_n[i * ekf->nx + j] = 0.0;
            for (int k = 0; k < ekf->nx; k++) {
                ekf->P_n[i * ekf->nx + j] += P_n_temp[i * ekf->nx + k] * temp2[k * ekf->nx + j];
            }
        }
    }

    // Add ekf.K_n * ekf.R * ekf.K_n' to P_n
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            temp1[i * ekf->nx + j] = 0.0;
            for (int k = 0; k < ekf->nx; k++) {
                temp1[i * ekf->nx + j] += ekf->K_n[i * ekf->nx + k] * ekf->R[k * ekf->nx + j];
            }
        }
    }
    
    for (int i = 0; i < ekf->nx; i++) {
        for (int j = 0; j < ekf->nx; j++) {
            ekf->P_n[i * ekf->nx + j] += temp1[i * ekf->nx + j];
        }
    }
    
    free(P_n_temp);
    free(temp1);
    free(temp2);
}
