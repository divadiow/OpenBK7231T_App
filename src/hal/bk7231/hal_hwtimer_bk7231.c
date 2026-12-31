#include "../hal_hwtimer.h"

#if PLATFORM_BEKEN

#include "../../new_common.h"
#include "bk_timer_pub.h"

// CMD_TIMER_INIT_PARAM_US only supports the 26 MHz bank (0..2).
// Timer 2 is reserved for SPI DMA. Never borrow the RTOS/watchdog bank.
#define MAX_TIMER BKTIMER1

static HWTimerCB timerHandlers[MAX_TIMER + 1];
static void* timerArguments[MAX_TIMER + 1];

static void BK_ISR_CB(UINT8 t)
{
	if(t <= MAX_TIMER && timerHandlers[t]) timerHandlers[t](timerArguments[t]);
}

int HAL_BKTimerStartChecked(int8_t timer)
{
	UINT32 ch = timer;
	if(timer < 0 || timer > MAX_TIMER || !timerHandlers[timer]) return 0;
	return sddev_control((char*)TIMER_DEV_NAME, CMD_TIMER_UNIT_ENABLE, &ch) == BK_TIMER_SUCCESS;
}

int8_t HAL_RequestHWTimer(float requestPeriodUs, float* realPeriodUs, HWTimerCB callback, void* arg)
{
	int8_t t;
	timer_param_t params = { 0, 1, (UINT32)requestPeriodUs, BK_ISR_CB };
	if(!callback) return -1;
	taskENTER_CRITICAL();
	for(t = 0; t <= MAX_TIMER; t++)
		if(!timerHandlers[t]) break;
	if(t > MAX_TIMER)
		t = -1;
	else
	{
		timerArguments[t] = arg;
		timerHandlers[t] = callback;
		params.channel = t;
		// Initialisation itself enables the unit. Publish the callback before it.
		if(sddev_control((char*)TIMER_DEV_NAME, CMD_TIMER_INIT_PARAM_US, &params) != BK_TIMER_SUCCESS ||
			!HAL_BKTimerStartChecked(t))
		{
			HAL_HWTimerDeinit(t);
			t = -1;
		}
	}
	taskEXIT_CRITICAL();
	if(t >= 0 && realPeriodUs) *realPeriodUs = requestPeriodUs;
	return t;
}

void HAL_HWTimerStart(int8_t timer)
{
	HAL_BKTimerStartChecked(timer);
}

void HAL_HWTimerStop(int8_t timer)
{
	UINT32 ch = timer;
	if(timer < 0 || timer > MAX_TIMER || !timerHandlers[timer]) return;
	sddev_control((char*)TIMER_DEV_NAME, CMD_TIMER_UNIT_DISABLE, &ch);
}

void HAL_HWTimerDeinit(int8_t timer)
{
	if(timer < 0 || timer > MAX_TIMER) return;
	taskENTER_CRITICAL();
	HAL_HWTimerStop(timer);
	timerHandlers[timer] = NULL;
	timerArguments[timer] = NULL;
	taskEXIT_CRITICAL();
}

#endif
