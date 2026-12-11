#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "drv_bl0937_trace_csv.h"

typedef struct {
	char data[12000];
	size_t used, chunk, fail_after;
	int fail_value;
} sink_t;

static int sink_write(void *context, const char *data, size_t length)
{
	sink_t *sink = context;
	if (sink->fail_after && sink->used >= sink->fail_after)
		return sink->fail_value;
	if (sink->chunk && length > sink->chunk) length = sink->chunk;
	assert(sink->used + length < sizeof(sink->data));
	memcpy(sink->data + sink->used, data, length);
	sink->used += length;
	sink->data[sink->used] = 0;
	return (int)length;
}

int main(void)
{
	bltr_state_t state = {0};
	bltr_view_t view = {.generation = 3, .seen = 11, .start = 127,
		.count = 2, .freeze_reason = BLTR_FREEZE_MANUAL};
	bltr_metadata_t meta = {.build = "bltrace1_ALT", .app_base = "base",
		.sdk = "sdk", .chip = "BK7231N", .metering_algorithm = "paired_windows_v1", .tick_ms = 2,
		.pin_sel = 24, .pin_cf = 7, .pin_cf1 = 8, .min_v = 180, .max_v = 280};
	sink_t full = {0}, partial = {.chunk = 3};
	sink_t broken = {.chunk = 17, .fail_after = 200, .fail_value = -1};
	sink_t stopped = {.chunk = 17, .fail_after = 200, .fail_value = 0};
	state.generation = 3;
	state.state = BLTR_FROZEN;
	state.exporting = 1;
	state.rows[127] = (bltr_row_t){.seq = 10, .generation = 3,
		.entry_tick = 499, .snapshot_tick = 500, .calc_tick = 502,
		.calc_elapsed = 500, .snapshot_elapsed = 700, .v_elapsed = 700,
		.i_elapsed = 500, .raw_v = 1811, .raw_c = 421, .raw_p = 800,
		.raw_cf1 = 1811, .voltage = 240, .current = 5,
		.power_before = 1200, .power_after = 1200, .flags = 7,
		.sel = 1, .inverted = 0, .loglevel = 3, .logtype = 2};
	state.rows[0] = state.rows[127];
	state.rows[0].seq = 11;
	state.rows[0].power_before = 9000;
	state.rows[0].power_after = 1200;

	/* Catches missing partial-write retry and wrapped-ring ordering errors. */
	assert(bltr_write_csv(&state, &view, &meta, sink_write, &full));
	assert(bltr_write_csv(&state, &view, &meta, sink_write, &partial));
	assert(full.used == partial.used && !memcmp(full.data, partial.data, full.used));
	const char *first = strstr(full.data,
		"10,3,499,500,502,500,700,700,500,1811,421,800,1811,240,5,1200,1200,7,1,0,3,2\r\n");
	const char *second = strstr(full.data,
		"11,3,499,500,502,500,700,700,500,1811,421,800,1811,240,5,9000,1200,7,1,0,3,2\r\n");
	assert(first && second && first < second);
	assert(strstr(full.data, "# expected_records,2\r\n"));
	assert(strstr(full.data, "# metering_algorithm,paired_windows_v1\r\n"));
	assert(strstr(full.data, "# complete,2,3\r\n"));

	/* A truncated download must not claim success or emit its completion marker. */
	assert(!bltr_write_csv(&state, &view, &meta, sink_write, &broken));
	assert(!strstr(broken.data, "# complete,"));
	assert(!bltr_write_csv(&state, &view, &meta, sink_write, &stopped));
	assert(!strstr(stopped.data, "# complete,"));

	/* Never export a live or stale ring. */
	state.state = BLTR_ARMED;
	assert(!bltr_write_csv(&state, &view, &meta, sink_write, &partial));
	state.state = BLTR_FROZEN;
	view.generation = 2;
	assert(!bltr_write_csv(&state, &view, &meta, sink_write, &partial));
	puts("CSV tests passed: partial writes, ordered wrap, raw/clamped power, truncation, export state");
	return 0;
}
