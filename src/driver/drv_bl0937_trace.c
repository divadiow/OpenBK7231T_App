#include "../new_common.h"
#include "drv_bl0937_trace.h"

#if ENABLE_BL0937_TRACE && ENABLE_DRIVER_BL0937 && PLATFORM_BEKEN_NEW

#include <math.h>
#include "../httpserver/new_http.h"
#include "../logging/logging.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "drv_bl0937_trace_csv.h"

/* Diagnostic build only. Keep these source revisions with the downloaded
 * evidence; the accompanying patch identifies the instrumentation itself. */
#define BLTR_APP_BASE "323b861736eca4326628555fddfc488725346cc4"
#define BLTR_SDK "f5a64d4cda03bac6d885f4f30c27bbd3435c5e3a"

extern int GPIO_HLW_SEL, GPIO_HLW_CF, GPIO_HLW_CF1;
extern bool g_invertSEL;
extern float BL0937_PMAX;

static bltr_state_t trace_state;
static bltr_window_t trace_window;
static bltr_metadata_t trace_metadata;
static float default_v_cal, default_c_cal, default_p_cal;
static bool trace_registered;

void BL0937Trace_Reset(uint32_t tick)
{
	GLOBAL_INT_DECLARATION();
	GLOBAL_INT_DISABLE();
	bltr_window_reset(&trace_window, tick);
	bltr_freeze(&trace_state, BLTR_FREEZE_REINIT);
	GLOBAL_INT_RESTORE();
}

bool BL0937Trace_Begin(bltr_row_t *row, uint32_t cf1, bool sel, bool inverted)
{
	/* The caller already holds the count-snapshot interrupt mask. The pinned
 * ALT SDK's xTaskGetTickCount preserves the prior interrupt mask. */
	bltr_window_sample(&trace_window, row, xTaskGetTickCount(), sel, inverted);
	row->raw_cf1 = cf1;
	row->loglevel = (uint8_t)g_loglevel;
	row->logtype = (uint8_t)direct_serial_log;
	return bltr_stamp(&trace_state, row);
}

void BL0937Trace_End(bltr_row_t *row)
{
	float min_v, max_v;
	bool active;
	GLOBAL_INT_DECLARATION();
	GLOBAL_INT_DISABLE();
	active = row->generation == trace_state.generation &&
		(trace_state.state == BLTR_ARMED || trace_state.state == BLTR_POST_TRIGGER);
	min_v = trace_state.min_v;
	max_v = trace_state.max_v;
	GLOBAL_INT_RESTORE();
	if (!active) return;

	/* Float work is outside the interrupt mask; append is a bounded RAM copy.
 * There is no logging, allocation, flash write or network I/O on this path. */
	bltr_classify(row, min_v, max_v, 1000u / portTICK_PERIOD_MS);
	GLOBAL_INT_DISABLE();
	bltr_append(&trace_state, row);
	GLOBAL_INT_RESTORE();
}

static bool trace_arm(float min_v, float max_v)
{
	bool armed;
	GLOBAL_INT_DECLARATION();
	GLOBAL_INT_DISABLE();
	armed = bltr_arm(&trace_state, min_v, max_v);
	if (armed) {
		trace_metadata.build = USER_SW_VER;
		trace_metadata.app_base = BLTR_APP_BASE;
		trace_metadata.sdk = BLTR_SDK;
		trace_metadata.chip = PLATFORM_MCU_NAME;
		trace_metadata.metering_algorithm = "paired_windows_v1";
		trace_metadata.tick_ms = portTICK_PERIOD_MS;
		trace_metadata.arm_tick = xTaskGetTickCount();
		trace_metadata.pin_sel = GPIO_HLW_SEL;
		trace_metadata.pin_cf = GPIO_HLW_CF;
		trace_metadata.pin_cf1 = GPIO_HLW_CF1;
		trace_metadata.inverted = g_invertSEL;
		trace_metadata.voltage_cal = CFG_GetPowerMeasurementCalibrationFloat(CFG_OBK_VOLTAGE, default_v_cal);
		trace_metadata.current_cal = CFG_GetPowerMeasurementCalibrationFloat(CFG_OBK_CURRENT, default_c_cal);
		trace_metadata.power_cal = CFG_GetPowerMeasurementCalibrationFloat(CFG_OBK_POWER, default_p_cal);
		trace_metadata.power_max = BL0937_PMAX;
		trace_metadata.loglevel = g_loglevel;
		trace_metadata.logtype = direct_serial_log;
		trace_metadata.log_features = logfeatures;
		trace_metadata.min_v = min_v;
		trace_metadata.max_v = max_v;
	}
	GLOBAL_INT_RESTORE();
	return armed;
}

static int trace_socket_write(void *context, const char *data, size_t length)
{
	http_request_t *request = context;
	return send(request->fd, data, length, 0);
}

static bool trace_send_text(http_request_t *request, const char *text)
{
	size_t length = strlen(text), offset = 0;
	int sent;
	while (offset < length) {
		sent = trace_socket_write(request, text + offset, length - offset);
		if (sent <= 0 || (size_t)sent > length - offset) return false;
		offset += (size_t)sent;
	}
	return true;
}

static int trace_error(http_request_t *request, int status, const char *message)
{
	char header[160];
	snprintf(header, sizeof(header), "HTTP/1.1 %d Error\r\nContent-Type: text/plain\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n", status);
	if (trace_send_text(request, header)) trace_send_text(request, message);
	return 0;
}

static int trace_download(http_request_t *request)
{
	bltr_view_t view;
	bltr_metadata_t metadata;
	bool exporting;
	GLOBAL_INT_DECLARATION();
	GLOBAL_INT_DISABLE();
	exporting = bltr_export_begin(&trace_state, &view);
	if (exporting) metadata = trace_metadata;
	GLOBAL_INT_RESTORE();
	if (!exporting)
		return trace_error(request, 409, "Capture is not frozen, or another download is in progress. Wait for the trigger, or use Freeze now.\r\n");

	/* State stays frozen and re-arm is refused, but interrupts and the driver
 * mutex remain free for the entire network transfer. */
	if (trace_send_text(request, "HTTP/1.1 200 OK\r\nContent-Type: text/csv; charset=utf-8\r\nContent-Disposition: attachment; filename=\"bl0937-trace.csv\"\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n"))
		bltr_write_csv(&trace_state, &view, &metadata, trace_socket_write, request);
	GLOBAL_INT_DISABLE();
	bltr_export_end(&trace_state);
	GLOBAL_INT_RESTORE();
	return 0;
}

static bool trace_float_arg(const char *body, const char *name, float *value)
{
	char text[32], *end;
	int length = http_getRawArg(body, name, text, sizeof(text));
	if (length <= 0 || length >= (int)sizeof(text)) return false;
	*value = (float)strtod(text, &end);
	return end != text && *end == 0 && isfinite(*value);
}

static int trace_page(http_request_t *request)
{
	char action[16], body[192], arg[16];
	unsigned int state, count, remaining, reason, exporting;
	uint32_t seen, trigger;
	float min_v, max_v;
	bool changed;
	GLOBAL_INT_DECLARATION();

	/* Registered URLs are prefix matched. Restrict this handler to its own
 * endpoint, allowing the server's usual URL with or without a leading /. */
	const char *url = request->url;
	if (*url == '/') url++;
	if (strncmp(url, "bl0937trace", 11) || (url[11] && url[11] != '?'))
		return trace_error(request, 404, "Unknown trace endpoint.\r\n");
	if (request->method == HTTP_POST) {
		if (!request->bodystart || request->bodylen <= 0 || request->bodylen >= (int)sizeof(body))
			return trace_error(request, 400, "Missing or oversized form.\r\n");
		memcpy(body, request->bodystart, request->bodylen);
		body[request->bodylen] = 0;
		http_getRawArg(body, "action", action, sizeof(action));
		if (!strcmp(action, "arm")) {
			if (!trace_float_arg(body, "min_v", &min_v) ||
				!trace_float_arg(body, "max_v", &max_v) || min_v <= 0 || min_v >= max_v)
				return trace_error(request, 400, "Enter finite voltage limits with 0 < minimum < maximum.\r\n");
			if (!trace_arm(min_v, max_v))
				return trace_error(request, 409, "A download is in progress. Retry after it finishes.\r\n");
		} else if (!strcmp(action, "freeze")) {
			GLOBAL_INT_DISABLE();
			changed = bltr_freeze(&trace_state, BLTR_FREEZE_MANUAL);
			state = trace_state.state;
			GLOBAL_INT_RESTORE();
			if (!changed && state != BLTR_FROZEN)
				return trace_error(request, 409, "Start a capture before freezing it.\r\n");
		} else {
			return trace_error(request, 400, "Unknown capture action.\r\n");
		}
		trace_send_text(request, "HTTP/1.1 303 See Other\r\nLocation: /bl0937trace\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
		return 0;
	}
	if (request->method != HTTP_GET)
		return trace_error(request, 405, "Use GET to view or download, POST to start or freeze.\r\n");
	if (http_getArg(request->url, "csv", arg, sizeof(arg)) && !strcmp(arg, "1"))
		return trace_download(request);

	GLOBAL_INT_DISABLE();
	state = trace_state.state; count = trace_state.count;
	remaining = trace_state.post_remaining; reason = trace_state.freeze_reason;
	exporting = trace_state.exporting; seen = trace_state.seen; trigger = trace_state.trigger_seq;
	min_v = trace_state.min_v; max_v = trace_state.max_v;
	GLOBAL_INT_RESTORE();
	if (state == BLTR_DISARMED) { min_v = 180; max_v = 280; }
	if (!trace_send_text(request, "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n")) return 0;
	http_html_start(request, "BL0937 trace");
	const char *names[] = {"Disarmed", "Recording", "Capturing after trigger", "Frozen"};
	hprintf255(request, "<h2>BL0937 diagnostic capture</h2><p><b>%s</b> &mdash; %u saved samples, %lu seen.</p>",
		names[state < 4 ? state : 0], count, (unsigned long)seen);
	if (state == BLTR_POST_TRIGGER)
		hprintf255(request, "<p>Trigger at sample %lu. Collecting %u more samples.</p>", (unsigned long)trigger, remaining);
	if (state == BLTR_FROZEN)
		hprintf255(request, "<p>Frozen by %s. Download the CSV before starting another capture or rebooting.</p>",
			reason == BLTR_FREEZE_TRIGGER ? "an anomaly" : reason == BLTR_FREEZE_REINIT ? "pin reinitialization" : "Freeze now");
	poststr(request, "<p>1. Start capture. 2. Leave the device running normally. 3. Refresh this page and download once frozen, or use Freeze now for a comparison.</p>");
	poststr(request, "<p>The last 128 samples are held in RAM. An anomaly keeps eight further samples, then freezes. The first four samples after Start do not trigger. A reboot clears the capture.</p>");
	poststr(request, "<form method='post' action='/bl0937trace'><input type='hidden' name='action' value='arm'>");
	hprintf255(request, "<label>Voltage minimum <input name='min_v' type='number' step='any' value='%.1f' required></label><br>", (double)min_v);
	hprintf255(request, "<label>Voltage maximum <input name='max_v' type='number' step='any' value='%.1f' required></label><br>", (double)max_v);
	poststr(request, "<button type='submit'>Start new capture (replaces saved data)</button></form>");
	poststr(request, "<form method='post' action='/bl0937trace'><input type='hidden' name='action' value='freeze'><button type='submit'>Freeze now</button></form>");
	if (state == BLTR_FROZEN && !exporting)
		poststr(request, "<p><a href='/bl0937trace?csv=1' download='bl0937-trace.csv'>Download CSV</a></p>");
	poststr(request, "<p><a href='/bl0937trace'>Refresh status</a> | <a href='/'>Home</a></p>");
	poststr(request, "<p>Automatic triggers: voltage outside the limits, nonfinite readings, zero calculation interval, or the existing PowerMax filter. Logging and metering settings are unchanged by this page.</p>");
	poststr(request, "<p>No automatic refresh is used. Keep calibration and pin settings unchanged during a capture. This test build uses corrected timing calculations and records the results for comparison.</p>");
	http_html_end(request);
	return 0;
}

void BL0937Trace_Init(float default_voltage_cal, float default_current_cal,
	float default_power_cal)
{
	default_v_cal = default_voltage_cal;
	default_c_cal = default_current_cal;
	default_p_cal = default_power_cal;
	if (!trace_registered) {
		if (HTTP_RegisterCallback("/bl0937trace", HTTP_ANY, trace_page, 1) >= 0)
			trace_registered = true;
		else
			addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "BL0937 trace page registration failed");
	}
}

#endif
