/* Host integration fixture. Driver and calibration function bodies are inserted
 * from Git's pinned base and the working tree by driver_parity.py. The tests
 * exercise their real arithmetic; only hardware and trace-storage boundaries
 * are replaced. Trace state-machine behavior is tested by the core suite. */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "drv_bl0937_trace_core.h"

typedef uint32_t portTickType;
typedef int commandResult_t;
#define portTICK_PERIOD_MS 2u
#define PLATFORM_BEKEN 1
#ifndef PLATFORM_BEKEN_NEW
#define PLATFORM_BEKEN_NEW 1
#endif
#define GLOBAL_INT_DECLARATION()
#define GLOBAL_INT_DISABLE() fake_irq_disable()
#define GLOBAL_INT_RESTORE() fake_irq_restore()
#define LOG_INFO 0
#define LOG_FEATURE_ENERGYMETER 0
#define PWR_CAL_MULTIPLY 1
#define CFG_OBK_POWER_MAX 0
#define INTERRUPT_FALLING 0
#define DEFAULT_VOLTAGE_CAL 0.13253012048f
#define DEFAULT_CURRENT_CAL 0.0118577075f
#define DEFAULT_POWER_CAL 1.5f

enum { IOR_BL0937_SEL_n, IOR_BL0937_SEL, IOR_BL0937_CF, IOR_BL0937_CF1 };
int GPIO_HLW_SEL = 24, GPIO_HLW_CF = 7, GPIO_HLW_CF1 = 8;
bool g_invertSEL = false, g_sel = true;
uint32_t res_v, res_c, res_p;
volatile uint32_t g_vc_pulses, g_p_pulses;
static portTickType pulseStamp;
float BL0937_PMAX = 3680.0f, last_p;
static int cal_type = PWR_CAL_MULTIPLY;
static float voltage_cal = 0.24f, current_cal = 0.01f, power_cal = 1.2f;
static int latest_raw_voltage, latest_raw_power;
static float latest_raw_current;

static const char *case_name;
static int failures, irq_depth, timer_stage, publication_count, sel_writes, log_count;
static uint32_t entry_now, snapshot_now, calculation_now;
static uint32_t input_cf1, input_cf, initial_stamp;
static bool original_sel, original_inverted, capture_enabled = true;
static float observed_v, observed_c, observed_p;
static unsigned begin_count, end_count, trace_init_count, trace_reset_count;
static bltr_row_t captured_row;
static uint32_t trace_reset_tick;
static float trace_default_v, trace_default_c, trace_default_p;

#define CHECK(condition, message) do { if (!(condition)) { \
    fprintf(stderr, "FAIL [%s]: %s\n", case_name, message); failures++; \
} } while (0)

static uint32_t float_bits(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}
static bool close_float(float actual, float expected) {
    if (isnan(expected)) return isnan(actual);
    if (isinf(expected)) return isinf(actual) && signbit(actual) == signbit(expected);
    return isfinite(actual) && fabsf(actual - expected) <= 0.002f;
}
static void fake_irq_disable(void) {
    CHECK(irq_depth == 0, "counter critical section unexpectedly nested");
    irq_depth = 1;
    timer_stage = 1;
}
static void fake_irq_restore(void) {
    CHECK(irq_depth == 1, "counter critical section was not active");
    CHECK(g_vc_pulses == 0 && g_p_pulses == 0,
          "original pulse counters were not consumed before IRQ restore");
    irq_depth = 0;
    timer_stage = 2;
    /* Pulses arriving after the original snapshot must survive the trace. */
    g_vc_pulses += 2;
    g_p_pulses += 3;
}
portTickType xTaskGetTickCount(void) {
    /* Instrumentation adds time reads. Time is controlled by the physical
     * stage, not by the number of calls to this stub. */
    return timer_stage == 0 ? entry_now : timer_stage == 1 ? snapshot_now : calculation_now;
}
int PIN_FindPinIndexForRole(int role, int fallback) { (void)role; return fallback; }
void HAL_PIN_SetOutputValue(int pin, bool value) {
    (void)pin;
    if (irq_depth) {
        CHECK(g_vc_pulses == input_cf1, "CF1 reset moved before SEL switch");
        CHECK(g_p_pulses == input_cf, "CF reset moved before SEL switch");
        CHECK(value == !original_sel, "SEL did not switch exactly once");
    }
    sel_writes++;
}
void HAL_DetachInterrupt(int pin) { (void)pin; }
void HAL_PIN_Setup_Output(int pin) { (void)pin; }
void HAL_PIN_Setup_Input_Pullup(int pin) { (void)pin; }
void HAL_AttachInterrupt(int pin, int mode, void (*callback)(int)) {
    (void)pin; (void)mode; (void)callback;
}
float CFG_GetPowerMeasurementCalibrationFloat(int index, float fallback) {
    (void)index; return fallback;
}
void BL_Shared_Init(void) {}
void PwrCal_Init(int type, float voltage, float current, float power) {
    cal_type = type; voltage_cal = voltage; current_cal = current; power_cal = power;
}
commandResult_t BL0937_PowerMax(const void *context, const char *command, const char *args, int flags) {
    (void)context; (void)command; (void)args; (void)flags; return 0;
}
void CMD_RegisterCommand(const char *name,
        commandResult_t (*callback)(const void *, const char *, const char *, int), void *context) {
    (void)name; (void)callback; (void)context;
}
void addLogAdv(int level, int feature, const char *message) {
    (void)level; (void)feature; (void)message; log_count++;
}
void BL_ProcessUpdate(float voltage, float current, float power, float frequency, float energy) {
    (void)frequency; (void)energy;
    CHECK(irq_depth == 0, "publication moved inside IRQ critical section");
    observed_v = voltage; observed_c = current; observed_p = power;
    publication_count++;
}
void BL0937Trace_Init(float voltage, float current, float power) {
    trace_init_count++;
    trace_default_v = voltage; trace_default_c = current; trace_default_p = power;
}
void BL0937Trace_Reset(uint32_t tick) {
    trace_reset_count++;
    trace_reset_tick = tick;
}
bool BL0937Trace_Begin(bltr_row_t *row, uint32_t raw_cf1, bool sel, bool inverted) {
    begin_count++;
    CHECK(irq_depth == 1, "trace snapshot is outside original counter lock");
    CHECK(raw_cf1 == input_cf1 && g_vc_pulses == input_cf1 && g_p_pulses == input_cf,
          "trace snapshot did not see original pulse counters");
    CHECK(sel == original_sel && inverted == original_inverted,
          "trace snapshot uses post-switch SEL or wrong inversion");
    CHECK(row->entry_tick == entry_now, "callback entry time was not captured");
    CHECK(row->flags == 0 && row->raw_v == 0 && row->raw_c == 0 && row->raw_p == 0,
          "local trace row carries stale fields");
    row->snapshot_tick = xTaskGetTickCount();
    row->snapshot_elapsed = row->snapshot_tick - initial_stamp;
    row->raw_cf1 = raw_cf1;
    row->sel = (uint8_t)sel;
    row->inverted = (uint8_t)inverted;
    return capture_enabled;
}
void BL0937Trace_End(bltr_row_t *row) {
    end_count++;
    CHECK(irq_depth == 0, "trace completion is inside pulse-counter lock");
    CHECK(g_vc_pulses == 2 && g_p_pulses == 3,
          "trace completion consumed pulses arriving after snapshot");
    captured_row = *row;
}

/* CALIBRATION_FUNCTIONS */

/* DRIVER_FUNCTIONS */

typedef struct {
    const char *name;
    uint32_t previous, entry, snapshot, calculation;
    bool sel, inverted;
    uint32_t retained_v, retained_c, cf1, cf;
    float last_power, want_v, want_c, want_p, want_before;
    uint32_t want_raw_v, want_raw_c;
    bool clamped;
} fixture_t;

/* Literal outcomes are independently derived, including deliberately preserving
 * today's erroneous readings: this is trace-only firmware, not a meter fix. */
static const fixture_t fixtures[] = {
    {"normal_voltage", 0, 500, 500, 500, true, false, 0, 0, 1000, 1000,
        0, 240, 0, 1200, 1200, 1000, 0, false},
    {"normal_current", 500, 1000, 1000, 1000, false, false, 1000, 0, 500, 1000,
        1200, 240, 5, 1200, 1200, 1000, 500, false},
    {"delayed_voltage_1400ms", 1000, 1700, 1700, 1700, true, false, 1000, 500, 1400, 1400,
        1200, 240, 3.571428571f, 1200, 1200, 1400, 500, false},
    {"following_current_600ms", 1700, 2000, 2000, 2000, false, false, 1400, 500, 300, 600,
        1200, 560, 5, 1200, 1200, 1400, 300, false},
    {"same_tick", 2000, 2000, 2000, 2000, true, false, 1400, 300, 0, 0,
        1200, NAN, INFINITY, NAN, NAN, 0, 300, false},
    {"tick_wrap", UINT32_MAX - 249u, 250, 250, 250, true, false, 1000, 500, 1000, 1000,
        1200, 240, 5, 1200, 1200, 1000, 500, false},
    {"power_limit", 0, 500, 500, 500, true, false, 1000, 500, 1000, 5000,
        1200, 240, 5, 1200, 6000, 1000, 500, true},
    {"power_limit_equal_last", 0, 500, 500, 500, true, false, 1000, 500, 1000, 5000,
        6000, 240, 5, 6000, 6000, 1000, 500, true},
    {"inverted_voltage", 0, 500, 500, 500, false, true, 0, 500, 1000, 1000,
        1200, 240, 5, 1200, 1200, 1000, 500, false},
    {"inverted_current", 0, 500, 500, 500, true, true, 1000, 0, 500, 1000,
        1200, 240, 5, 1200, 1200, 1000, 500, false},
    {"timestamp_after_unlock", 0, 490, 500, 1000, true, false, 1000, 500, 1000, 1000,
        1200, 120, 2.5f, 600, 600, 1000, 500, false}
};

static void run_case(const fixture_t *f, bool check_trace, bool armed) {
    case_name = f->name;
    irq_depth = timer_stage = publication_count = sel_writes = log_count = 0;
    begin_count = end_count = 0;
    memset(&captured_row, 0, sizeof(captured_row));
    input_cf1 = g_vc_pulses = f->cf1;
    input_cf = g_p_pulses = f->cf;
    pulseStamp = initial_stamp = f->previous;
    original_sel = g_sel = f->sel;
    original_inverted = g_invertSEL = f->inverted;
    res_v = f->retained_v; res_c = f->retained_c; res_p = 0;
    last_p = f->last_power;
    voltage_cal = 0.24f; current_cal = 0.01f; power_cal = 1.2f;
    entry_now = f->entry; snapshot_now = f->snapshot; calculation_now = f->calculation;
    capture_enabled = armed;

    BL0937_RunEverySecond();

    CHECK(close_float(observed_v, f->want_v), "voltage changed from literal baseline");
    CHECK(close_float(observed_c, f->want_c), "current changed from literal baseline");
    CHECK(close_float(observed_p, f->want_p), "active power changed from literal baseline");
    CHECK(close_float(last_p, f->want_p), "last-power state changed");
    CHECK(res_v == f->want_raw_v && res_c == f->want_raw_c && res_p == f->cf,
          "original raw sample state changed");
    CHECK(g_vc_pulses == 2 && g_p_pulses == 3, "post-snapshot pulses were overwritten");
    CHECK(pulseStamp == f->calculation, "original calculation timestamp moved");
    CHECK(g_sel == !f->sel && sel_writes == 1, "SEL writes changed");
    CHECK(irq_depth == 0 && publication_count == 1, "publication/IRQ boundary changed");
    CHECK(log_count == (f->clamped ? 1 : 0), "sampling added or removed logger work");

#if !ENABLE_BL0937_TRACE || !PLATFORM_BEKEN_NEW
    CHECK(begin_count == 0 && end_count == 0, "trace hooks ran in an excluded build");
#endif
    if (check_trace) {
        CHECK(begin_count == 1, "one trace snapshot was expected, but hook is missing or duplicated");
        CHECK(end_count == (armed ? 1u : 0u), "trace completion does not respect active capture");
        if (armed && end_count == 1) {
            CHECK(captured_row.entry_tick == f->entry && captured_row.snapshot_tick == f->snapshot,
                  "trace entry/snapshot timestamps are wrong");
            CHECK(captured_row.calc_tick == f->calculation &&
                  captured_row.calc_elapsed == (uint32_t)(f->calculation - f->previous),
                  "trace calculation timestamp/interval is wrong");
            CHECK(captured_row.raw_cf1 == f->cf1 && captured_row.raw_v == f->want_raw_v &&
                  captured_row.raw_c == f->want_raw_c && captured_row.raw_p == f->cf,
                  "trace records different raw counts from actual calculation");
            CHECK(captured_row.sel == f->sel && captured_row.inverted == f->inverted,
                  "trace selector metadata changed after capture");
            CHECK(close_float(captured_row.voltage, f->want_v) &&
                  close_float(captured_row.current, f->want_c), "trace V/I differ from published readings");
            CHECK(close_float(captured_row.power_before, f->want_before),
                  "pre-PowerMax reading was lost or replaced by clamped value");
            CHECK(close_float(captured_row.power_after, f->want_p),
                  "post-PowerMax reading differs from actual publication");
            CHECK(!!(captured_row.flags & BLTR_F_POWER_LIMIT) == f->clamped,
                  "trace does not identify the actual PowerMax branch");
        }
    }
    /* Stable, exact fingerprints allow comparison with the pinned original. */
    printf("%s/%s V=%08x I=%08x P=%08x last=%08x raw=%u,%u,%u pending=%u,%u stamp=%u sel=%u logs=%d\n",
        f->name, armed ? "armed" : "disarmed", float_bits(observed_v), float_bits(observed_c),
        float_bits(observed_p), float_bits(last_p), res_v, res_c, res_p,
        g_vc_pulses, g_p_pulses, pulseStamp, g_sel, log_count);
}

static void run_init_case(void) {
    case_name = "initialization";
    irq_depth = timer_stage = 0;
    trace_init_count = trace_reset_count = 0;
    entry_now = 12345;
    g_sel = true;
    g_vc_pulses = 77; g_p_pulses = 88;
    BL0937_Init();
#if ENABLE_BL0937_TRACE && PLATFORM_BEKEN_NEW
    CHECK(trace_init_count == 1, "trace initialization did not receive calibration defaults");
    CHECK(trace_default_v == DEFAULT_VOLTAGE_CAL && trace_default_c == DEFAULT_CURRENT_CAL &&
          trace_default_p == DEFAULT_POWER_CAL, "trace calibration defaults do not match driver initialization");
    CHECK(trace_reset_count == 1 && trace_reset_tick == pulseStamp && pulseStamp == entry_now,
          "trace window reset does not match original pin-init counter boundary");
#else
    CHECK(trace_init_count == 0 && trace_reset_count == 0, "trace initialization ran in an excluded build");
#endif
    CHECK(g_vc_pulses == 0 && g_p_pulses == 0 && pulseStamp == entry_now,
          "initial pulse-counter/timestamp reset changed");
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    if (strcmp(argv[1], "init") == 0) {
        run_init_case();
    } else {
        bool check_trace = strcmp(argv[1], "trace") == 0;
        for (unsigned i = 0; i < sizeof(fixtures) / sizeof(fixtures[0]); i++) {
            run_case(&fixtures[i], check_trace, true);
            run_case(&fixtures[i], check_trace, false);
        }
    }
    if (failures) fprintf(stderr, "%d integration assertions failed\n", failures);
    return failures ? 1 : 0;
}
