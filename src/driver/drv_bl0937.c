// HLW8012 aka BL0937
#include "drv_bl0937.h"
#include "../obk_config.h"
#include "../hal/hal_pins.h"
#include "../new_pins.h"

#if ENABLE_DRIVER_BL0937

//dummy
#include <math.h>

#include "../cmnds/cmd_public.h"
#include "../hal/hal_pins.h"
#include "../logging/logging.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "drv_bl_shared.h"
#include "drv_pwrCal.h"
#include "drv_uart.h"

#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
#include "drv_bl0937_trace.h"
#endif

#define DEFAULT_VOLTAGE_CAL 0.13253012048f
#define DEFAULT_CURRENT_CAL 0.0118577075f
#define DEFAULT_POWER_CAL 1.5f

// Those can be set by Web page pins configurator
// The below are default values for Mycket smart socket
int GPIO_HLW_SEL = 24; // pwm4
bool g_invertSEL = false;
int GPIO_HLW_CF = 7;
int GPIO_HLW_CF1 = 8;

bool g_sel = true;
uint32_t res_v = 0;
uint32_t res_c = 0;
uint32_t res_p = 0;
float BL0937_PMAX = 3680.0f;
float last_p = 0.0f;

volatile uint32_t g_vc_pulses = 0;
volatile uint32_t g_p_pulses = 0;
static portTickType pulseStamp;
// Each retained CF1 count belongs to its own completed selector window.
// A zero duration means that channel has not been sampled since pin setup.
static portTickType voltageTicks;
static portTickType currentTicks;


void HlwCf1Interrupt(int pinNum)
{
	g_vc_pulses++;
}
void HlwCfInterrupt(int pinNum)
{
	g_p_pulses++;
}

commandResult_t BL0937_PowerMax(const void* context, const char* cmd, const char* args, int cmdFlags)
{
	float maxPower;

	if(args == 0 || *args == 0)
	{
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "This command needs one argument");
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	maxPower = atof(args);
	if((maxPower > 200.0) && (maxPower < 7200.0f))
	{
		BL0937_PMAX = maxPower;
		// UPDATE: now they are automatically saved
		CFG_SetPowerMeasurementCalibrationFloat(CFG_OBK_POWER_MAX, BL0937_PMAX);
		{
			char dbg[128];
			snprintf(dbg, sizeof(dbg), "PowerMax: set max to %f\n", BL0937_PMAX);
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, dbg);
		}
	}
	return CMD_RES_OK;
}

void BL0937_Shutdown_Pins()
{
	HAL_DetachInterrupt(GPIO_HLW_CF);
	HAL_DetachInterrupt(GPIO_HLW_CF1);
}

void BL0937_Init_Pins()
{
	int tmp;

	// if not found, this will return the already set value
	tmp = PIN_FindPinIndexForRole(IOR_BL0937_SEL_n, -1);
	if(tmp != -1)
	{
		g_invertSEL = true;
		GPIO_HLW_SEL = tmp;
	}
	else
	{
		g_invertSEL = false;
		GPIO_HLW_SEL = PIN_FindPinIndexForRole(IOR_BL0937_SEL, GPIO_HLW_SEL);
	}
	GPIO_HLW_CF = PIN_FindPinIndexForRole(IOR_BL0937_CF, GPIO_HLW_CF);
	GPIO_HLW_CF1 = PIN_FindPinIndexForRole(IOR_BL0937_CF1, GPIO_HLW_CF1);

	BL0937_PMAX = CFG_GetPowerMeasurementCalibrationFloat(CFG_OBK_POWER_MAX, BL0937_PMAX);

	HAL_PIN_Setup_Output(GPIO_HLW_SEL);
	HAL_PIN_SetOutputValue(GPIO_HLW_SEL, g_sel);

	HAL_PIN_Setup_Input_Pullup(GPIO_HLW_CF1);
	HAL_PIN_Setup_Input_Pullup(GPIO_HLW_CF);

	HAL_AttachInterrupt(GPIO_HLW_CF, INTERRUPT_FALLING, HlwCfInterrupt);
	HAL_AttachInterrupt(GPIO_HLW_CF1, INTERRUPT_FALLING, HlwCf1Interrupt);

#if PLATFORM_BEKEN
	GLOBAL_INT_DECLARATION();
	GLOBAL_INT_DISABLE();
#endif
	g_vc_pulses = 0;
	g_p_pulses = 0;
	res_v = res_c = res_p = 0;
	voltageTicks = currentTicks = 0;
	last_p = 0.0f;
	PwrCal_ResetSamples();
	pulseStamp = xTaskGetTickCount();
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
	BL0937Trace_Reset(pulseStamp);
#endif
#if PLATFORM_BEKEN
	GLOBAL_INT_RESTORE();
#endif
}

void BL0937_Init(void)
{
	BL_Shared_Init();

	PwrCal_Init(PWR_CAL_MULTIPLY, DEFAULT_VOLTAGE_CAL, DEFAULT_CURRENT_CAL,
		DEFAULT_POWER_CAL);

	//cmddetail:{"name":"PowerMax","args":"[MaxPowerInW]",
	//cmddetail:"descr":"Sets the maximum power limit for BL measurement used to filter incorrect values",
	//cmddetail:"fn":"BL0937_PowerMax","file":"driver/drv_bl0937.c","requires":"",
	//cmddetail:"examples":""}
	CMD_RegisterCommand("PowerMax", BL0937_PowerMax, NULL);

	BL0937_Init_Pins();
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
	BL0937Trace_Init(DEFAULT_VOLTAGE_CAL, DEFAULT_CURRENT_CAL, DEFAULT_POWER_CAL);
#endif
}

void BL0937_RunEverySecond(void)
{
	float final_v;
	float final_c;
	float final_p;
	float voltageHz;
	float currentHz;
	float powerHz;
	bool bNeedRestart;
	portTickType ticksElapsed;
	portTickType xPassedTicks;
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
	bltr_row_t traceRow = {0};
	bool traceActive;
	traceRow.entry_tick = xTaskGetTickCount();
#endif

	bNeedRestart = false;
	if(g_invertSEL)
	{
		if(GPIO_HLW_SEL != PIN_FindPinIndexForRole(IOR_BL0937_SEL_n, GPIO_HLW_SEL))
		{
			bNeedRestart = true;
		}
	}
	else
	{
		if(GPIO_HLW_SEL != PIN_FindPinIndexForRole(IOR_BL0937_SEL, GPIO_HLW_SEL))
		{
			bNeedRestart = true;
		}
	}
	if(GPIO_HLW_CF != PIN_FindPinIndexForRole(IOR_BL0937_CF, GPIO_HLW_CF))
	{
		bNeedRestart = true;
	}
	if(GPIO_HLW_CF1 != PIN_FindPinIndexForRole(IOR_BL0937_CF1, GPIO_HLW_CF1))
	{
		bNeedRestart = true;
	}


#if PLATFORM_BEKEN
	GLOBAL_INT_DECLARATION();
	GLOBAL_INT_DISABLE();
#else

#endif

#if 1
	if(bNeedRestart)
	{
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "BL0937 pins have changed, will reset the interrupts");

		BL0937_Shutdown_Pins();
		BL0937_Init_Pins();
#if PLATFORM_BEKEN
		GLOBAL_INT_RESTORE();
#else

#endif
		return;
	}


#endif
	// Use the counter boundary, before IRQ restoration can delay this task.
	xPassedTicks = xTaskGetTickCount();
	ticksElapsed = (portTickType)(xPassedTicks - pulseStamp);
	if(ticksElapsed == 0)
	{
		// A timer catch-up callback may run within the same RTOS tick. Keep
		// its pulses and selector state for the next measurable window.
#if PLATFORM_BEKEN
		GLOBAL_INT_RESTORE();
#endif
		return;
	}
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
	traceActive = BL0937Trace_Begin(&traceRow, g_vc_pulses, g_sel, g_invertSEL);
#endif
	if(g_sel)
	{
		if(g_invertSEL)
		{
			res_c = g_vc_pulses;
			currentTicks = ticksElapsed;
		}
		else
		{
			res_v = g_vc_pulses;
			voltageTicks = ticksElapsed;
		}
		g_sel = false;
	}
	else
	{
		if(g_invertSEL)
		{
			res_v = g_vc_pulses;
			voltageTicks = ticksElapsed;
		}
		else
		{
			res_c = g_vc_pulses;
			currentTicks = ticksElapsed;
		}
		g_sel = true;
	}
	HAL_PIN_SetOutputValue(GPIO_HLW_SEL, g_sel);
	g_vc_pulses = 0;

	res_p = g_p_pulses;
	g_p_pulses = 0;
	pulseStamp = xPassedTicks;
#if PLATFORM_BEKEN
	GLOBAL_INT_RESTORE();
#else

#endif
	//addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,"Voltage pulses %i, current %i, power %i", res_v, res_c, res_p);

	// Normalize before calibration so calibration commands see the same
	// pulse frequency as the displayed reading, including fractional Hz.
	voltageHz = voltageTicks ? (float)res_v * (1000.0f / (float)portTICK_PERIOD_MS) / (float)voltageTicks : 0.0f;
	currentHz = currentTicks ? (float)res_c * (1000.0f / (float)portTICK_PERIOD_MS) / (float)currentTicks : 0.0f;
	powerHz = (float)res_p * (1000.0f / (float)portTICK_PERIOD_MS) / (float)ticksElapsed;
	PwrCal_ScaleFloat(voltageHz, currentHz, powerHz, &final_v, &final_c, &final_p);
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
	traceRow.power_before = final_p;
#endif

	/* patch to limit max power reading, filter random reading errors */
	if(!isfinite(last_p))
		last_p = 0.0f;
	if(final_p > BL0937_PMAX)
	{
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
		traceRow.flags |= BLTR_F_POWER_LIMIT;
#endif
		/* MAX value breach, use last value */
		{
			char dbg[128];
			snprintf(dbg, sizeof(dbg), "Power reading: %f exceeded MAX limit: %f, Last: %f\n", final_p, BL0937_PMAX, last_p);
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, dbg);
		}
		final_p = last_p;
	}
	else if(!isfinite(final_p))
	{
		// NaN does not compare greater than PowerMax. Never cache or publish it.
		final_p = last_p;
	}
	else
	{
		/* Valid value save for next time */
		last_p = final_p;
	}
#if 0
	{
		char dbg[128];
		snprintf(dbg, sizeof(dbg), "Voltage %f, current %f, power %f\n", final_v, final_c, final_p);
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, dbg);
	}
#endif
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
	if(traceActive) {
		traceRow.calc_tick = xPassedTicks;
		traceRow.calc_elapsed = ticksElapsed;
		traceRow.raw_v = res_v;
		traceRow.raw_c = res_c;
		traceRow.raw_p = res_p;
		traceRow.voltage = final_v;
		traceRow.current = final_c;
		traceRow.power_after = final_p;
		BL0937Trace_End(&traceRow);
	}
#endif
	if(!isfinite(final_v) || !isfinite(final_c) || !isfinite(final_p))
		return;
	BL_ProcessUpdate(final_v, final_c, final_p, NAN, NAN);
}

// close ENABLE_DRIVER_BL0937
#endif

