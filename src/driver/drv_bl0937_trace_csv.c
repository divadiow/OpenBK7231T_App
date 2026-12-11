#include "drv_bl0937_trace_csv.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static bool bltr_csv_line(bltr_writer_t writer, void *context,
	const char *format, ...)
{
	char buffer[512];
	va_list args;
	int length, sent;
	size_t offset = 0;
	va_start(args, format);
	length = vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);
	if (length < 0 || (size_t)length >= sizeof(buffer)) return false;
	while (offset < (size_t)length) {
		sent = writer(context, buffer + offset, (size_t)length - offset);
		if (sent <= 0 || (size_t)sent > (size_t)length - offset) return false;
		offset += (size_t)sent;
	}
	return true;
}

bool bltr_write_csv(const bltr_state_t *state, const bltr_view_t *view,
	const bltr_metadata_t *metadata, bltr_writer_t writer, void *context)
{
	unsigned int i;
	const bltr_row_t *row;
	if (!state || !view || !metadata || !writer ||
		state->state != BLTR_FROZEN || !state->exporting ||
		state->generation != view->generation ||
		view->start >= BLTR_CAPACITY || view->count > BLTR_CAPACITY)
		return false;

#define LINE(...) do { if (!bltr_csv_line(writer, context, __VA_ARGS__)) return false; } while (0)
	LINE("# bl0937_trace_format,1\r\n");
	LINE("# build,%s\r\n# app_base,%s\r\n# sdk,%s\r\n# chip,%s\r\n",
		metadata->build, metadata->app_base, metadata->sdk, metadata->chip);
	LINE("# metering_algorithm,%s\r\n", metadata->metering_algorithm ? metadata->metering_algorithm : "unspecified");
	LINE("# tick_ms,%lu\r\n# arm_tick,%lu\r\n# generation,%lu\r\n",
		(unsigned long)metadata->tick_ms, (unsigned long)metadata->arm_tick,
		(unsigned long)view->generation);
	LINE("# pins_sel_cf_cf1,%d,%d,%d\r\n# inverted_sel,%d\r\n",
		metadata->pin_sel, metadata->pin_cf, metadata->pin_cf1, metadata->inverted);
	LINE("# calibration_at_arm_v_c_p,%.9g,%.9g,%.9g\r\n# power_max_at_arm,%.9g\r\n",
		(double)metadata->voltage_cal, (double)metadata->current_cal,
		(double)metadata->power_cal, (double)metadata->power_max);
	LINE("# loglevel_logtype_features_at_arm,%d,%d,%lu\r\n# trigger_voltage_limits,%.9g,%.9g\r\n",
		metadata->loglevel, metadata->logtype, (unsigned long)metadata->log_features,
		(double)metadata->min_v, (double)metadata->max_v);
	LINE("# seen,%lu\r\n# trigger_seq,%lu\r\n# freeze_reason,%u\r\n# expected_records,%u\r\n",
		(unsigned long)view->seen, (unsigned long)view->trigger_seq,
		(unsigned int)view->freeze_reason, (unsigned int)view->count);
	LINE("# freeze_reasons,0=none,1=manual,2=trigger,3=pin_reinit\r\n");
	LINE("# flags,1=v_valid,2=i_valid,4=snapshot_valid,8=zero_dt,16=nonfinite,32=v_low,64=v_high,128=power_limit,256=timing,512=trigger\r\n");
	LINE("# note,paired-window timing correction; durations are ticks; first four captured rows do not auto-trigger; zero-tick callbacks produce no row\r\n");
	LINE("seq,generation,entry_tick,snapshot_tick,calc_tick,calc_elapsed,snapshot_elapsed,v_elapsed,i_elapsed,raw_v,raw_c,raw_p,raw_cf1,voltage,current,power_before,power_after,flags,sel,inverted,loglevel,logtype\r\n");
	for (i = 0; i < view->count; i++) {
		row = &state->rows[(view->start + i) % BLTR_CAPACITY];
		LINE("%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.9g,%.9g,%.9g,%.9g,%lu,%u,%u,%u,%u\r\n",
			(unsigned long)row->seq, (unsigned long)row->generation,
			(unsigned long)row->entry_tick, (unsigned long)row->snapshot_tick,
			(unsigned long)row->calc_tick, (unsigned long)row->calc_elapsed,
			(unsigned long)row->snapshot_elapsed, (unsigned long)row->v_elapsed,
			(unsigned long)row->i_elapsed, (unsigned long)row->raw_v,
			(unsigned long)row->raw_c, (unsigned long)row->raw_p,
			(unsigned long)row->raw_cf1, (double)row->voltage,
			(double)row->current, (double)row->power_before,
			(double)row->power_after, (unsigned long)row->flags,
			(unsigned int)row->sel, (unsigned int)row->inverted,
			(unsigned int)row->loglevel, (unsigned int)row->logtype);
	}
	LINE("# complete,%u,%lu\r\n", (unsigned int)view->count,
		(unsigned long)view->generation);
#undef LINE
	return true;
}
