/* Hardware/HTTP boundaries only are substituted. The recorder, CSV writer and
 * complete endpoint implementation are compiled from the production sources. */
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "drv_bl0937_trace.h"
#include "drv_bl0937_trace_csv.h"
#include "new_http.h"

#define ENABLE_BL0937_TRACE 1
#define ENABLE_DRIVER_BL0937 1
#define PLATFORM_BEKEN_NEW 1
#define PLATFORM_MCU_NAME "BK7231N"
#define USER_SW_VER "bltrace1_ALT"
#define portTICK_PERIOD_MS 2
#define GLOBAL_INT_DECLARATION() int irq_previous
#define GLOBAL_INT_DISABLE() do { irq_previous = irq_depth; irq_depth++; } while (0)
#define GLOBAL_INT_RESTORE() do { irq_depth = irq_previous; } while (0)
#define CFG_OBK_VOLTAGE 0
#define CFG_OBK_CURRENT 1
#define CFG_OBK_POWER 2
#define LOG_ERROR 1
#define LOG_FEATURE_ENERGYMETER 14

static int irq_depth;
static uint32_t fake_tick;
static http_callback_fn endpoint;
static int endpoint_auth;
static char reply[40000];
static size_t reply_used;
static int fail_send;
int GPIO_HLW_SEL = 24, GPIO_HLW_CF = 7, GPIO_HLW_CF1 = 8;
bool g_invertSEL;
float BL0937_PMAX = 3680;
int g_loglevel = 3;
unsigned int logfeatures = 123;
volatile int direct_serial_log = 2;
const char *g_build_str = "test bltrace1_ALT";
const char httpMimeTypeHTML[] = "text/html";

static uint32_t xTaskGetTickCount(void) { return fake_tick; }
static float CFG_GetPowerMeasurementCalibrationFloat(int index, float fallback)
{ (void)index; return fallback; }
static void addLogAdv(int level, int feature, const char *format, ...)
{ (void)level; (void)feature; (void)format; }
static int trace_test_send(int fd, const void *data, size_t length, int flags)
{
	(void)fd; (void)flags;
	assert(irq_depth == 0); /* Catches network output while interrupts are masked. */
	if (fail_send) return -1;
	assert(reply_used + length < sizeof(reply));
	memcpy(reply + reply_used, data, length);
	reply_used += length;
	reply[reply_used] = 0;
	return (int)length;
}
#define send trace_test_send

int HTTP_RegisterCallback(const char *url, int method, http_callback_fn fn, int auth)
{
	assert(!strcmp(url, "/bl0937trace") && method == HTTP_ANY);
	endpoint = fn; endpoint_auth = auth;
	return 0;
}
int poststr(http_request_t *request, const char *s)
{ return s ? send(request->fd, s, strlen(s), 0) : 0; }
int hprintf255(http_request_t *request, const char *format, ...)
{
	char text[256]; va_list args;
	va_start(args, format); vsnprintf(text, sizeof(text), format, args); va_end(args);
	return poststr(request, text);
}
void http_setup(http_request_t *request, const char *type)
{ hprintf255(request, "HTTP/1.1 200 OK\r\nContent-Type: %s\r\n\r\n", type); }
void http_html_start(http_request_t *request, const char *name)
{ hprintf255(request, "<html><h1>%s</h1>", name); }
void http_html_end(http_request_t *request) { poststr(request, "</html>"); }
int http_getRawArg(const char *base, const char *name, char *out, int max)
{
	size_t key = strlen(name); out[0] = 0;
	while (base && *base) {
		if (!strncmp(base, name, key) && base[key] == '=') {
			size_t length = strcspn(base + key + 1, "&");
			size_t full_length = length;
			if (length >= (size_t)max) length = (size_t)max - 1;
			memcpy(out, base + key + 1, length); out[length] = 0;
			return (int)full_length;
		}
		base = strchr(base, '&'); if (base) base++;
	}
	return 0;
}
int http_getArg(const char *url, const char *name, char *out, int max)
{ const char *q = strchr(url, '?'); return http_getRawArg(q ? q + 1 : "", name, out, max); }

/* INSERT_PRODUCTION_WRAPPER */

static void request(int method, const char *url, const char *body)
{
	http_request_t r = {0};
	r.method = method; r.url = (char *)url; r.bodystart = (char *)body;
	r.bodylen = body ? (int)strlen(body) : 0; r.fd = 4;
	reply_used = 0; reply[0] = 0;
	endpoint(&r);
	assert(irq_depth == 0);
}

static void sample(uint32_t tick, float voltage)
{
	bltr_row_t row = {0};
	fake_tick = tick; row.entry_tick = tick;
	irq_depth++;
	bool active = BL0937Trace_Begin(&row, 100, (tick / 500) % 2, false);
	irq_depth--;
	if (active) {
		row.calc_tick = tick; row.calc_elapsed = 500;
		row.raw_v = 100; row.raw_c = 20; row.raw_p = 50;
		row.voltage = voltage; row.current = 5;
		row.power_before = row.power_after = 1200;
		BL0937Trace_End(&row);
	}
}

int main(void)
{
	BL0937Trace_Reset(0);
	BL0937Trace_Init(0.1f, 0.2f, 1.5f);
	assert(endpoint && endpoint_auth == 1);
	request(HTTP_GET, "bl0937trace", NULL);
	assert(strstr(reply, "Disarmed"));
	/* GET requests must not mutate capture state. */
	request(HTTP_GET, "bl0937trace?action=arm", NULL);
	assert(strstr(reply, "Disarmed"));
	/* Malformed thresholds must not discard an existing capture. */
	request(HTTP_POST, "bl0937trace", "action=arm&min_v=nan&max_v=280");
	assert(strstr(reply, "400"));
	request(HTTP_POST, "bl0937trace", "action=arm&min_v=1.00000000000000000000000000000000junk&max_v=280");
	assert(strstr(reply, "400"));
	request(HTTP_POST, "bl0937trace", "action=arm&min_v=180&max_v=280");
	assert(strstr(reply, "303"));
	request(HTTP_GET, "bl0937trace?csv=1", NULL);
	assert(strstr(reply, "409"));
	for (unsigned i = 1; i <= 4; i++) sample(i * 500, 240);
	sample(2500, 560);
	request(HTTP_GET, "bl0937trace", NULL);
	assert(strstr(reply, "Capturing after trigger"));
	for (unsigned i = 6; i <= 13; i++) sample(i * 500, 240);
	request(HTTP_GET, "bl0937trace", NULL);
	assert(strstr(reply, "Frozen"));
	request(HTTP_GET, "bl0937trace?csv=1", NULL);
	assert(strstr(reply, "Content-Disposition: attachment; filename=\"bl0937-trace.csv\""));
	assert(strstr(reply, "# complete,13,1\r\n"));
	assert(strstr(reply, "# metering_algorithm,paired_windows_v1\r\n"));
	assert(g_loglevel == 3 && direct_serial_log == 2);
	/* A failed send must release export ownership so a later download/rearm works. */
	fail_send = 1; request(HTTP_GET, "bl0937trace?csv=1", NULL); fail_send = 0;
	request(HTTP_POST, "bl0937trace", "action=arm&min_v=180&max_v=280");
	assert(strstr(reply, "303"));
	sample(7000, 240);
	BL0937Trace_Reset(7000);
	request(HTTP_GET, "bl0937trace?csv=1", NULL);
	assert(strstr(reply, "# freeze_reason,3\r\n"));
	assert(strstr(reply, "# complete,1,2\r\n"));
	puts("HTTP tests passed: authenticated route, POST controls, validation, auto-freeze, download, failed-send release, pin-reset freeze");
	return 0;
}
