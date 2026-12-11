#ifndef DRV_BL0937_TRACE_CORE_H
#define DRV_BL0937_TRACE_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define BLTR_CAPACITY 128u
#define BLTR_POST_SAMPLES 8u
#define BLTR_WARMUP_SAMPLES 4u

enum {
	BLTR_F_V_VALID = 1u << 0,
	BLTR_F_I_VALID = 1u << 1,
	BLTR_F_SNAPSHOT_VALID = 1u << 2,
	BLTR_F_ZERO_DT = 1u << 3,
	BLTR_F_NONFINITE = 1u << 4,
	BLTR_F_V_LOW = 1u << 5,
	BLTR_F_V_HIGH = 1u << 6,
	BLTR_F_POWER_LIMIT = 1u << 7,
	BLTR_F_TIMING = 1u << 8,
	BLTR_F_TRIGGER = 1u << 9
};

enum {
	BLTR_DISARMED = 0,
	BLTR_ARMED,
	BLTR_POST_TRIGGER,
	BLTR_FROZEN
};

enum {
	BLTR_FREEZE_NONE = 0,
	BLTR_FREEZE_MANUAL,
	BLTR_FREEZE_TRIGGER,
	BLTR_FREEZE_REINIT
};

typedef struct {
	uint32_t seq, generation;
	uint32_t entry_tick, snapshot_tick, calc_tick, calc_elapsed;
	uint32_t snapshot_elapsed, v_elapsed, i_elapsed;
	uint32_t raw_v, raw_c, raw_p, raw_cf1;
	float voltage, current, power_before, power_after;
	uint32_t flags;
	uint8_t sel, inverted, loglevel, logtype;
} bltr_row_t;

typedef struct {
	uint32_t previous_tick, v_elapsed, i_elapsed;
	uint32_t valid_flags;
} bltr_window_t;

/* Zero initialization produces a disarmed trace. The caller serializes all
 * access to state, including stamp/append and export begin/end. A frozen ring
 * may be read without a lock while exporting is true; re-arm is then refused.
 * Window bookkeeping belongs to the single sampling task and is independent
 * of capture arm/reset. The sampler must clear each local row before use. */
typedef struct {
	bltr_row_t rows[BLTR_CAPACITY];
	uint32_t generation, seen, trigger_seq;
	uint16_t write, count;
	uint8_t post_remaining, state, exporting, freeze_reason;
	float min_v, max_v;
} bltr_state_t;

typedef struct {
	uint32_t generation, seen, trigger_seq;
	uint16_t start, count;
	uint8_t freeze_reason;
} bltr_view_t;

/* Reset establishes a known counter-window start, including across tick wrap.
 * Sample uses SEL before the driver flips it. It changes only timing, SEL and
 * phase-validity fields; raw counts and the driver's readings are untouched. */
void bltr_window_reset(bltr_window_t *window, uint32_t tick);
void bltr_window_sample(bltr_window_t *window, bltr_row_t *row,
	uint32_t tick, bool sel, bool inverted);

/* Arm requires finite thresholds with 0 < min_v < max_v. Stamp is called at
 * the counter snapshot, under the caller's lock. Re-arm makes old stamps
 * stale. Only one sampling producer may have an outstanding stamped row. */
bool bltr_arm(bltr_state_t *state, float min_v, float max_v);
bool bltr_stamp(const bltr_state_t *state, bltr_row_t *row);

/* Pure classification: preserves validity and caller-set POWER_LIMIT flags;
 * refreshes other anomaly flags. TIMING means an interval outside 50%-150% of
 * nominal_ticks (disabled when zero); it annotates and never auto-triggers.
 * POWER_LIMIT must be set by the caller when the actual clamp branch runs. */
void bltr_classify(bltr_row_t *row, float min_v, float max_v,
	uint32_t nominal_ticks);

/* The first four accepted rows are warm-up, still retaining anomaly flags.
 * The first qualifying later anomaly triggers eight subsequent accepted rows.
 * A full ring then holds 119 prior rows, the trigger row, and eight later rows.
 * Append refuses stale generations, duplicate/out-of-order stamps and any
 * row after freezing. It copies the input; the TRIGGER bit is in the ring. */
bool bltr_append(bltr_state_t *state, const bltr_row_t *row);
bool bltr_freeze(bltr_state_t *state, uint8_t reason);

/* Export only succeeds for a frozen trace with no current exporter. It keeps
 * all rows immutable until export_end, including across failed HTTP sends. */
bool bltr_export_begin(bltr_state_t *state, bltr_view_t *view);
void bltr_export_end(bltr_state_t *state);

#endif
