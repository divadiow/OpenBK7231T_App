#include "drv_bl0937_trace_core.h"

#include <math.h>

void bltr_window_reset(bltr_window_t *window, uint32_t tick)
{
	window->previous_tick = tick;
	window->v_elapsed = 0u;
	window->i_elapsed = 0u;
	window->valid_flags = BLTR_F_SNAPSHOT_VALID;
}

void bltr_window_sample(bltr_window_t *window, bltr_row_t *row,
	uint32_t tick, bool sel, bool inverted)
{
	uint32_t elapsed = tick - window->previous_tick;
	window->previous_tick = tick;
	if (sel != inverted) {
		window->v_elapsed = elapsed;
		window->valid_flags |= BLTR_F_V_VALID;
	} else {
		window->i_elapsed = elapsed;
		window->valid_flags |= BLTR_F_I_VALID;
	}
	row->snapshot_tick = tick;
	row->snapshot_elapsed = elapsed;
	row->v_elapsed = window->v_elapsed;
	row->i_elapsed = window->i_elapsed;
	row->sel = sel ? 1u : 0u;
	row->inverted = inverted ? 1u : 0u;
	row->flags &= ~(BLTR_F_V_VALID | BLTR_F_I_VALID | BLTR_F_SNAPSHOT_VALID);
	row->flags |= window->valid_flags;
}

bool bltr_arm(bltr_state_t *state, float min_v, float max_v)
{
	if (state->exporting || !isfinite(min_v) || !isfinite(max_v) ||
		min_v <= 0.0f || min_v >= max_v)
		return false;
	state->generation++;
	state->seen = 0u;
	state->trigger_seq = 0u;
	state->write = 0u;
	state->count = 0u;
	state->post_remaining = 0u;
	state->state = BLTR_ARMED;
	state->freeze_reason = BLTR_FREEZE_NONE;
	state->min_v = min_v;
	state->max_v = max_v;
	return true;
}

bool bltr_stamp(const bltr_state_t *state, bltr_row_t *row)
{
	if (state->state != BLTR_ARMED && state->state != BLTR_POST_TRIGGER)
		return false;
	row->generation = state->generation;
	row->seq = state->seen + 1u;
	return true;
}

static bool bltr_outside_interval(uint32_t elapsed, uint32_t nominal)
{
	return (uint64_t)elapsed * 2u < (uint64_t)nominal ||
		(uint64_t)elapsed * 2u > (uint64_t)nominal * 3u;
}

void bltr_classify(bltr_row_t *row, float min_v, float max_v,
	uint32_t nominal_ticks)
{
	row->flags &= BLTR_F_V_VALID | BLTR_F_I_VALID |
		BLTR_F_SNAPSHOT_VALID | BLTR_F_POWER_LIMIT;
	if (row->calc_elapsed == 0u ||
		((row->flags & BLTR_F_SNAPSHOT_VALID) && row->snapshot_elapsed == 0u))
		row->flags |= BLTR_F_ZERO_DT;
	if (!isfinite(row->voltage) || !isfinite(row->current) ||
		!isfinite(row->power_before) || !isfinite(row->power_after))
		row->flags |= BLTR_F_NONFINITE;
	if ((row->flags & BLTR_F_V_VALID) && isfinite(row->voltage)) {
		if (row->voltage < min_v)
			row->flags |= BLTR_F_V_LOW;
		if (row->voltage > max_v)
			row->flags |= BLTR_F_V_HIGH;
	}
	if (nominal_ticks != 0u &&
		(bltr_outside_interval(row->calc_elapsed, nominal_ticks) ||
		((row->flags & BLTR_F_SNAPSHOT_VALID) &&
		bltr_outside_interval(row->snapshot_elapsed, nominal_ticks))))
		row->flags |= BLTR_F_TIMING;
}

bool bltr_append(bltr_state_t *state, const bltr_row_t *row)
{
	bltr_row_t *saved;
	const uint32_t trigger_flags = BLTR_F_ZERO_DT | BLTR_F_NONFINITE |
		BLTR_F_V_LOW | BLTR_F_V_HIGH | BLTR_F_POWER_LIMIT;
	if ((state->state != BLTR_ARMED && state->state != BLTR_POST_TRIGGER) ||
		row->generation != state->generation || row->seq != state->seen + 1u)
		return false;

	saved = &state->rows[state->write];
	*saved = *row;
	saved->flags &= ~BLTR_F_TRIGGER;
	state->write = (uint16_t)((state->write + 1u) % BLTR_CAPACITY);
	if (state->count < BLTR_CAPACITY)
		state->count++;
	state->seen = row->seq;

	if (state->state == BLTR_POST_TRIGGER) {
		if (--state->post_remaining == 0u)
			bltr_freeze(state, BLTR_FREEZE_TRIGGER);
	} else if (state->seen > BLTR_WARMUP_SAMPLES &&
		(row->flags & trigger_flags) != 0u) {
		saved->flags |= BLTR_F_TRIGGER;
		state->trigger_seq = row->seq;
		state->post_remaining = BLTR_POST_SAMPLES;
		state->state = BLTR_POST_TRIGGER;
	}
	return true;
}

bool bltr_freeze(bltr_state_t *state, uint8_t reason)
{
	if (state->state != BLTR_ARMED && state->state != BLTR_POST_TRIGGER)
		return false;
	state->state = BLTR_FROZEN;
	state->post_remaining = 0u;
	state->freeze_reason = reason;
	return true;
}

bool bltr_export_begin(bltr_state_t *state, bltr_view_t *view)
{
	if (state->state != BLTR_FROZEN || state->exporting)
		return false;
	state->exporting = 1u;
	view->generation = state->generation;
	view->seen = state->seen;
	view->trigger_seq = state->trigger_seq;
	view->start = (uint16_t)((state->write + BLTR_CAPACITY - state->count) %
		BLTR_CAPACITY);
	view->count = state->count;
	view->freeze_reason = state->freeze_reason;
	return true;
}

void bltr_export_end(bltr_state_t *state)
{
	state->exporting = 0u;
}
