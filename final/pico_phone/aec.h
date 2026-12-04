#ifndef AEC_H
#define AEC_H

#include <stdint.h>

void aec_init(void);
void aec_process(const int16_t *far_end, const int16_t *near_end, int16_t *out, int n);

#endif