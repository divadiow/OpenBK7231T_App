#ifndef DRV_BL0937_TRACE_CSV_H
#define DRV_BL0937_TRACE_CSV_H

#include <stddef.h>
#include "drv_bl0937_trace_core.h"

typedef struct {
	const char *build, *app_base, *sdk, *chip, *metering_algorithm;
	uint32_t tick_ms, arm_tick, log_features;
	int pin_sel, pin_cf, pin_cf1, inverted, loglevel, logtype;
	float voltage_cal, current_cal, power_cal, power_max;
	float min_v, max_v;
} bltr_metadata_t;

/* A writer may accept fewer bytes than requested. Return <= 0 to abort.
 * The caller owns a frozen export for the entire operation. */
typedef int (*bltr_writer_t)(void *context, const char *data, size_t length);
bool bltr_write_csv(const bltr_state_t *state, const bltr_view_t *view,
	const bltr_metadata_t *metadata, bltr_writer_t writer, void *context);

#endif
