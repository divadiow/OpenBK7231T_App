#ifndef DRV_BL0937_TRACE_H
#define DRV_BL0937_TRACE_H

#include "drv_bl0937_trace_core.h"

void BL0937Trace_Init(float default_voltage_cal, float default_current_cal,
	float default_power_cal);
void BL0937Trace_Reset(uint32_t tick);
/* Called while the existing counter-snapshot interrupt mask is held. */
bool BL0937Trace_Begin(bltr_row_t *row, uint32_t cf1, bool sel, bool inverted);
void BL0937Trace_End(bltr_row_t *row);

#endif
