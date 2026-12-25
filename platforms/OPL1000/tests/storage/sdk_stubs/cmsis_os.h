#ifndef OPL1000_TEST_CMSIS_OS_H
#define OPL1000_TEST_CMSIS_OS_H
#include <stdint.h>
typedef void *osSemaphoreId;
typedef struct { int dummy; } osSemaphoreDef_t;
#define osWaitForever 0xffffffffu
osSemaphoreId osSemaphoreCreate(const osSemaphoreDef_t *def, int32_t count);
int32_t osSemaphoreWait(osSemaphoreId semaphore, uint32_t timeout);
int32_t osSemaphoreRelease(osSemaphoreId semaphore);
#endif
