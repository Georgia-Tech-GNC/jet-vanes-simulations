#include "state_transition_function.h"

void state_transition_function(const ekf_t *ekf, double *f) {
    // Main calculation
    double f1 = ekf->x_n[0] + ekf->x_n[1] * ekf->time_step + 0.5 * (ekf->time_step * ekf->time_step) * ekf->accelerometer;
    double f2 = ekf->x_n[1] + ekf->accelerometer * ekf->time_step;
    
    f[0] = f1;
    f[1] = f2;
}
