#ifndef USER_DWT_H
#define USER_DWT_H

#include <stdbool.h>
#include <stdint.h>

bool dwt_init(void);
uint32_t dwt_get_cycles(void);
uint32_t dwt_elapsed_cycles(uint32_t start_cycles);
uint32_t dwt_to_us(uint32_t cycles);
/* 短时忙等延时，不让出 CPU；任务延时请用 osDelay / osDelayUntil。 */
bool dwt_delay_us(uint32_t delay_us);

#endif
