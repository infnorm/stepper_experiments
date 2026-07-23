#ifndef STEPGEN_H
#define STEPGEN_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
void stepgen_init();
int32_t stepgen_get_step_count(int stepper_index);
void stepgen_set_frequency(int stepper_index,  int frequency, int direction);
void stepgen_reset(int32_t val);
const char* stepgen_get_state(int stepper_index);

#ifdef __cplusplus
}
#endif
#endif // STEPGEN_H