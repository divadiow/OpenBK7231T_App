#include "../../src/driver/drv_bl0937_trace_core.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned failures;

#define CHECK(condition) do { \
	if (!(condition)) { \
		fprintf(stderr, "%s:%d: check failed: %s\n", __func__, __LINE__, #condition); \
		failures++; \
		return; \
	} \
} while (0)

/* Catches using the newest interval for both retained phases, or inverting
 * the SEL mapping. Literal durations represent 1.4 s then 0.6 s at 500 Hz. */
static void test_retained_phase_durations(void)
{
	bltr_window_t window;
	bltr_row_t row = {0};
	bltr_window_reset(&window, 100u);

	row.raw_v = 123u;
	row.raw_c = 45u;
	row.raw_p = 67u;
	row.raw_cf1 = 89u;
	bltr_window_sample(&window, &row, 800u, true, false);
	CHECK(row.snapshot_tick == 800u);
	CHECK(row.snapshot_elapsed == 700u);
	CHECK(row.v_elapsed == 700u);
	CHECK(row.i_elapsed == 0u);
	CHECK((row.flags & BLTR_F_V_VALID) != 0u);
	CHECK((row.flags & BLTR_F_I_VALID) == 0u);
	CHECK((row.flags & BLTR_F_SNAPSHOT_VALID) != 0u);
	CHECK(row.sel == 1u && row.inverted == 0u);

	bltr_window_sample(&window, &row, 1100u, false, false);
	CHECK(row.snapshot_elapsed == 300u);
	CHECK(row.v_elapsed == 700u);
	CHECK(row.i_elapsed == 300u);
	CHECK((row.flags & (BLTR_F_V_VALID | BLTR_F_I_VALID)) ==
		(BLTR_F_V_VALID | BLTR_F_I_VALID));
	CHECK(row.sel == 0u);
	CHECK(row.raw_v == 123u && row.raw_c == 45u);
	CHECK(row.raw_p == 67u && row.raw_cf1 == 89u);
}

/* Catches applying the default SEL mapping to inverted-pin configurations. */
static void test_inverted_selector(void)
{
	bltr_window_t window;
	bltr_row_t row = {0};
	bltr_window_reset(&window, 10u);
	bltr_window_sample(&window, &row, 510u, true, true);
	CHECK(row.i_elapsed == 500u && row.v_elapsed == 0u);
	CHECK((row.flags & BLTR_F_I_VALID) != 0u);
	CHECK((row.flags & BLTR_F_V_VALID) == 0u);
	CHECK(row.sel == 1u && row.inverted == 1u);
	bltr_window_sample(&window, &row, 910u, false, true);
	CHECK(row.v_elapsed == 400u && row.i_elapsed == 500u);
}

/* Catches signed subtraction or loss of known start/phase validity on reset. */
static void test_tick_wrap_and_window_reset(void)
{
	bltr_window_t window;
	bltr_row_t row = {0};
	bltr_window_reset(&window, UINT32_MAX - 99u);
	bltr_window_sample(&window, &row, 400u, true, false);
	CHECK(row.snapshot_elapsed == 500u && row.v_elapsed == 500u);
	bltr_window_reset(&window, 900u);
	bltr_window_sample(&window, &row, 1200u, false, false);
	CHECK(row.snapshot_elapsed == 300u && row.i_elapsed == 300u);
	CHECK(row.v_elapsed == 0u);
	CHECK((row.flags & BLTR_F_V_VALID) == 0u);
}

/* Catches overwriting frozen rows, failing to overwrite oldest rows when full,
 * or freezing on the trigger instead of collecting eight later samples. */
static void test_ring_wrap_and_post_trigger_context(void)
{
	bltr_state_t state = {0};
	bltr_row_t row = {0};
	unsigned sample;
	CHECK(!bltr_stamp(&state, &row));
	CHECK(bltr_arm(&state, 180.0f, 280.0f));
	for (sample = 1u; sample <= 140u; sample++) {
		row.flags = 0u;
		row.raw_p = sample + 1000u;
		CHECK(bltr_stamp(&state, &row));
		CHECK(row.seq == sample && row.generation == 1u);
		CHECK(bltr_append(&state, &row));
	}
	CHECK(state.count == 128u);
	CHECK(state.rows[state.write].seq == 13u);
	CHECK(state.rows[(state.write + 127u) % 128u].seq == 140u);
	row.flags = BLTR_F_V_HIGH;
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_append(&state, &row));
	CHECK(state.state == BLTR_POST_TRIGGER && state.post_remaining == 8u);
	CHECK(state.trigger_seq == 141u);
	CHECK((state.rows[(state.write + 127u) % 128u].flags & BLTR_F_TRIGGER) != 0u);
	for (sample = 142u; sample <= 148u; sample++) {
		CHECK(bltr_stamp(&state, &row));
		CHECK(bltr_append(&state, &row));
		CHECK(state.state == BLTR_POST_TRIGGER);
	}
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_append(&state, &row));
	CHECK(state.state == BLTR_FROZEN);
	CHECK(state.freeze_reason == BLTR_FREEZE_TRIGGER);
	CHECK(state.post_remaining == 0u && state.seen == 149u);
	/* 119 prior rows (22..140), the trigger (141), and eight after (142..149). */
	CHECK(state.rows[state.write].seq == 22u);
	CHECK(state.rows[(state.write + 119u) % 128u].seq == 141u);
	CHECK(state.rows[(state.write + 127u) % 128u].seq == 149u);
	CHECK(!bltr_stamp(&state, &row));
	CHECK(!bltr_append(&state, &row));
	CHECK(state.seen == 149u);
}

/* Catches an in-flight pre-arm row contaminating the new capture or a duplicate
 * append consuming a post-trigger slot. No locking mock is needed: interleave
 * the actual public operations at the same boundaries as the two tasks. */
static void test_rearm_rejects_old_generation_and_duplicate_rows(void)
{
	bltr_state_t state = {0};
	bltr_row_t old_row = {0}, new_row = {0};
	CHECK(bltr_arm(&state, 180.0f, 280.0f));
	CHECK(bltr_stamp(&state, &old_row));
	CHECK(bltr_arm(&state, 190.0f, 270.0f));
	CHECK(!bltr_append(&state, &old_row));
	CHECK(state.count == 0u && state.seen == 0u);
	CHECK(bltr_stamp(&state, &new_row));
	CHECK(new_row.generation == 2u && new_row.seq == 1u);
	CHECK(bltr_append(&state, &new_row));
	CHECK(!bltr_append(&state, &new_row));
	CHECK(state.count == 1u && state.seen == 1u);
	CHECK(bltr_stamp(&state, &new_row));
	new_row.seq = 3u;
	CHECK(!bltr_append(&state, &new_row));
}

/* Catches warm-up triggering, omission of anomaly flags during warm-up, and
 * treating timing annotations alone as a trigger. */
static void test_warmup_and_timing_annotations(void)
{
	bltr_state_t state = {0};
	bltr_row_t row = {0};
	unsigned sample;
	const uint32_t anomalies[] = {BLTR_F_V_LOW, BLTR_F_NONFINITE,
		BLTR_F_ZERO_DT, BLTR_F_POWER_LIMIT};
	CHECK(bltr_arm(&state, 180.0f, 280.0f));
	for (sample = 0u; sample < 4u; sample++) {
		row.flags = anomalies[sample];
		CHECK(bltr_stamp(&state, &row));
		CHECK(bltr_append(&state, &row));
		CHECK(state.state == BLTR_ARMED);
		CHECK(state.rows[sample].flags == anomalies[sample]);
	}
	row.flags = BLTR_F_TIMING;
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_append(&state, &row));
	CHECK(state.state == BLTR_ARMED);
	row.flags = BLTR_F_ZERO_DT;
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_append(&state, &row));
	CHECK(state.state == BLTR_POST_TRIGGER && state.trigger_seq == 6u);
}

/* Catches dropping any supported anomaly from the trigger mask and an
 * off-by-one that delays the first eligible trigger beyond the fifth row. */
static void test_each_anomaly_triggers_after_exactly_four_warmup_rows(void)
{
	const uint32_t anomalies[] = {BLTR_F_ZERO_DT, BLTR_F_NONFINITE,
		BLTR_F_V_LOW, BLTR_F_V_HIGH, BLTR_F_POWER_LIMIT};
	unsigned anomaly, sample;
	for (anomaly = 0u; anomaly < sizeof(anomalies) / sizeof(anomalies[0]); anomaly++) {
		bltr_state_t state = {0};
		bltr_row_t row = {0};
		CHECK(bltr_arm(&state, 180.0f, 280.0f));
		for (sample = 0u; sample < 4u; sample++) {
			CHECK(bltr_stamp(&state, &row));
			CHECK(bltr_append(&state, &row));
		}
		row.flags = anomalies[anomaly];
		CHECK(bltr_stamp(&state, &row));
		CHECK(bltr_append(&state, &row));
		CHECK(state.state == BLTR_POST_TRIGGER && state.trigger_seq == 5u);
		CHECK(state.post_remaining == 8u);
	}
}

/* Catches allowing a row already stamped before a manual/reinit freeze to
 * overwrite the frozen capture, or overwriting the original freeze reason. */
static void test_freeze_preserves_capture(void)
{
	bltr_state_t state = {0}, frozen;
	bltr_row_t row = {0};
	CHECK(!bltr_freeze(&state, BLTR_FREEZE_MANUAL));
	CHECK(bltr_arm(&state, 180.0f, 280.0f));
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_append(&state, &row));
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_freeze(&state, BLTR_FREEZE_REINIT));
	frozen = state;
	CHECK(!bltr_append(&state, &row));
	CHECK(!bltr_freeze(&state, BLTR_FREEZE_MANUAL));
	CHECK(memcmp(&state, &frozen, sizeof(state)) == 0);
}

/* Catches silently accepting thresholds that can never trigger, and clearing
 * a captured event when a malformed arm request should have no effect. */
static void test_invalid_thresholds_preserve_capture(void)
{
	bltr_state_t state = {0}, frozen;
	const float thresholds[][2] = {
		{0.0f, 280.0f}, {-1.0f, 280.0f}, {280.0f, 280.0f},
		{281.0f, 280.0f}, {NAN, 280.0f}, {180.0f, NAN},
		{180.0f, INFINITY}, {-INFINITY, 280.0f}
	};
	unsigned i;
	CHECK(bltr_arm(&state, 180.0f, 280.0f));
	CHECK(bltr_freeze(&state, BLTR_FREEZE_MANUAL));
	frozen = state;
	for (i = 0u; i < sizeof(thresholds) / sizeof(thresholds[0]); i++) {
		CHECK(!bltr_arm(&state, thresholds[i][0], thresholds[i][1]));
		CHECK(memcmp(&state, &frozen, sizeof(state)) == 0);
	}
}

/* Catches allowing HTTP export of a live ring, allowing re-arm while the ring
 * is streamed, or reporting the physical ring order as chronological order. */
static void test_export_locks_immutable_chronological_view(void)
{
	bltr_state_t state = {0};
	bltr_row_t row = {0};
	bltr_view_t view = {0}, other_view = {0};
	unsigned sample;
	CHECK(!bltr_export_begin(&state, &view));
	CHECK(bltr_arm(&state, 180.0f, 280.0f));
	CHECK(!bltr_export_begin(&state, &view));
	for (sample = 1u; sample <= 135u; sample++) {
		CHECK(bltr_stamp(&state, &row));
		CHECK(bltr_append(&state, &row));
	}
	CHECK(bltr_freeze(&state, BLTR_FREEZE_MANUAL));
	CHECK(bltr_export_begin(&state, &view));
	CHECK(state.exporting != 0u);
	CHECK(view.start == 7u && view.count == 128u);
	CHECK(view.generation == 1u && view.seen == 135u && view.trigger_seq == 0u);
	CHECK(view.freeze_reason == BLTR_FREEZE_MANUAL);
	CHECK(state.rows[view.start].seq == 8u);
	CHECK(state.rows[(view.start + view.count - 1u) % 128u].seq == 135u);
	CHECK(!bltr_arm(&state, 190.0f, 270.0f));
	CHECK(!bltr_export_begin(&state, &other_view));
	CHECK(!bltr_append(&state, &row));
	CHECK(state.generation == 1u && state.count == 128u);
	bltr_export_end(&state);
	CHECK(state.exporting == 0u);
	CHECK(bltr_arm(&state, 190.0f, 270.0f));
	CHECK(state.generation == 2u && state.count == 0u);
	CHECK(bltr_stamp(&state, &row));
	CHECK(bltr_append(&state, &row));
	CHECK(bltr_freeze(&state, BLTR_FREEZE_MANUAL));
	CHECK(bltr_export_begin(&state, &view));
	CHECK(view.start == 0u && view.count == 1u && view.generation == 2u);
	bltr_export_end(&state);
}

/* Catches inverted/out-of-range comparisons and treating an unobserved phase
 * as a voltage fault. Bounds are inclusive; a following good reading clears
 * old anomaly bits without erasing the caller's real clamp-branch marker. */
static void test_classification_voltage_and_preserved_clamp(void)
{
	bltr_row_t row = {0};
	row.calc_elapsed = 500u;
	row.snapshot_elapsed = 500u;
	row.voltage = 179.0f;
	row.flags = BLTR_F_V_VALID | BLTR_F_I_VALID | BLTR_F_SNAPSHOT_VALID;
	bltr_classify(&row, 180.0f, 280.0f, 500u);
	CHECK((row.flags & BLTR_F_V_LOW) != 0u);
	CHECK((row.flags & BLTR_F_V_HIGH) == 0u);
	row.voltage = 281.0f;
	bltr_classify(&row, 180.0f, 280.0f, 500u);
	CHECK((row.flags & BLTR_F_V_HIGH) != 0u);
	CHECK((row.flags & BLTR_F_V_LOW) == 0u);
	row.voltage = 180.0f;
	row.flags |= BLTR_F_POWER_LIMIT | BLTR_F_TRIGGER;
	bltr_classify(&row, 180.0f, 280.0f, 500u);
	CHECK(row.flags == (BLTR_F_V_VALID | BLTR_F_I_VALID |
		BLTR_F_SNAPSHOT_VALID | BLTR_F_POWER_LIMIT));
	row.voltage = 280.0f;
	bltr_classify(&row, 180.0f, 280.0f, 500u);
	CHECK((row.flags & (BLTR_F_V_LOW | BLTR_F_V_HIGH)) == 0u);
	row.voltage = 0.0f;
	row.flags = 0u;
	bltr_classify(&row, 180.0f, 280.0f, 500u);
	CHECK((row.flags & (BLTR_F_V_LOW | BLTR_F_V_HIGH)) == 0u);
}

/* Catches overlooking NaN (which fails all normal comparisons), overlooking a
 * pre-filter power anomaly after clamping, or checking only one measurement. */
static void test_classification_nonfinite_values_and_zero_dt(void)
{
	bltr_row_t row = {0};
	float *values[] = {&row.voltage, &row.current, &row.power_before, &row.power_after};
	const float bad[] = {NAN, INFINITY, -INFINITY};
	unsigned field, value;
	row.calc_elapsed = 500u;
	for (field = 0u; field < 4u; field++) {
		for (value = 0u; value < 3u; value++) {
			*values[field] = bad[value];
			bltr_classify(&row, 180.0f, 280.0f, 0u);
			CHECK((row.flags & BLTR_F_NONFINITE) != 0u);
			*values[field] = 0.0f;
		}
	}
	bltr_classify(&row, 180.0f, 280.0f, 0u);
	CHECK((row.flags & BLTR_F_NONFINITE) == 0u);
	row.calc_elapsed = 0u;
	bltr_classify(&row, 180.0f, 280.0f, 0u);
	CHECK((row.flags & BLTR_F_ZERO_DT) != 0u);
	row.calc_elapsed = 500u;
	row.snapshot_elapsed = 0u;
	row.flags = BLTR_F_SNAPSHOT_VALID;
	bltr_classify(&row, 180.0f, 280.0f, 0u);
	CHECK((row.flags & BLTR_F_ZERO_DT) != 0u);
}

/* Catches failure to flag shortened or delayed windows, integer overflow for
 * large tick periods, and reporting an unknown snapshot interval as delayed. */
static void test_classification_timing_boundaries(void)
{
	bltr_row_t row = {0};
	const uint32_t elapsed[] = {249u, 250u, 750u, 751u};
	const bool flagged[] = {true, false, false, true};
	unsigned i;
	for (i = 0u; i < 4u; i++) {
		row.calc_elapsed = elapsed[i];
		row.flags = 0u;
		bltr_classify(&row, 180.0f, 280.0f, 500u);
		CHECK(((row.flags & BLTR_F_TIMING) != 0u) == flagged[i]);
		row.calc_elapsed = 500u;
		row.snapshot_elapsed = elapsed[i];
		row.flags = BLTR_F_SNAPSHOT_VALID;
		bltr_classify(&row, 180.0f, 280.0f, 500u);
		CHECK(((row.flags & BLTR_F_TIMING) != 0u) == flagged[i]);
	}
	row.calc_elapsed = UINT32_MAX;
	row.flags = 0u;
	bltr_classify(&row, 180.0f, 280.0f, UINT32_MAX);
	CHECK((row.flags & BLTR_F_TIMING) == 0u);
	bltr_classify(&row, 180.0f, 280.0f, 0u);
	CHECK((row.flags & BLTR_F_TIMING) == 0u);
}

int main(void)
{
	test_retained_phase_durations();
	test_inverted_selector();
	test_tick_wrap_and_window_reset();
	test_ring_wrap_and_post_trigger_context();
	test_rearm_rejects_old_generation_and_duplicate_rows();
	test_warmup_and_timing_annotations();
	test_each_anomaly_triggers_after_exactly_four_warmup_rows();
	test_freeze_preserves_capture();
	test_invalid_thresholds_preserve_capture();
	test_export_locks_immutable_chronological_view();
	test_classification_voltage_and_preserved_clamp();
	test_classification_nonfinite_values_and_zero_dt();
	test_classification_timing_boundaries();
	if (failures != 0u) {
		fprintf(stderr, "FAIL: %u trace core test(s)\n", failures);
		return EXIT_FAILURE;
	}
	puts("PASS: BL0937 trace core");
	return EXIT_SUCCESS;
}
