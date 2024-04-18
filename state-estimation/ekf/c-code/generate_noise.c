#include <stdlib.h>
#include <stdio.h>
#include <time.h>

void generate_noise(const double *data, int rows, int cols, double noise, double *noisy_data) {
    srand(time(NULL));
    
    for (int i = 0; i < rows * cols; i++) {
        double random_noise = ((double)rand() / RAND_MAX) * 2 * noise - noise;
        noisy_data[i] = data[i] * (1 + random_noise);
    }
}
