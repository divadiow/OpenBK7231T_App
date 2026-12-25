// Included by new_pins.c for the BL602 #2268 test only.
#include "bl_timer.h"
volatile unsigned int obk_bl602_entry[4];
static unsigned int p20_before[4], p20_after[4];
static unsigned int p20_start_us;
static int p20_initial, p20_channel, p20_ch1;
static bool p20_boot, p20_ready;
static struct {
	unsigned int us;
	unsigned char raw, stable, state, debounce, event;
	int channel1;
} p20_samples[40];
static volatile unsigned int p20_count;

static void p20_snapshot(unsigned int *v) {
	v[0] = *(volatile unsigned int *)0x40000128;
	v[1] = *(volatile unsigned int *)0x40000180;
	v[2] = *(volatile unsigned int *)0x40000188;
	v[3] = *(volatile unsigned int *)0x40000190;
}

static void p20_regs(http_request_t *r, const char *label, const volatile unsigned int *v) {
	hprintf255(r, "%s CFG10=%08X IN=%08X OUT=%08X OE=%08X P20(in/out/oe)=%u/%u/%u\n",
		label, v[0], v[1], v[2], v[3], (v[1] >> 20) & 1, (v[2] >> 20) & 1, (v[3] >> 20) & 1);
}

void BL602_P20_Report(http_request_t *r) {
	poststr(r, "<br><b>BL602 P20 boot trace #2268</b><pre style='text-align:left;overflow:auto'>");
	p20_regs(r, "ENTRY ", obk_bl602_entry);
	if (!p20_ready) {
		poststr(r, "No P20 Btn setup captured. Set P20 to Btn on channel 1, save and restart.</pre>");
		return;
	}
	p20_regs(r, "BEFORE", p20_before);
	p20_regs(r, "AFTER ", p20_after);
	unsigned int n = p20_count;
	hprintf255(r, "Init Btn=%d (0=pressed) channel=%d CH1=%d polls=%u/40\n", p20_initial, p20_channel, p20_ch1, n);
	poststr(r, "us since setup | raw stable debounce_ms state CH1 event\n");
	for (unsigned int i = 0; i < n; ++i) {
		const char *name = "-";
		switch (p20_samples[i].event) {
			case BTN_PRESS_DOWN: name = "DOWN"; break;
			case BTN_PRESS_UP: name = "UP"; break;
			case BTN_SINGLE_CLICK: name = "CLICK"; break;
			case BTN_DOUBLE_CLICK: name = "DOUBLE"; break;
			case BTN_LONG_RRESS_START: name = "LONG"; break;
			case BTN_LONG_PRESS_HOLD: name = "HOLD"; break;
			case BTN_NONE_PRESS: break;
			default: name = "OTHER"; break;
		}
		hprintf255(r, "%u | %d %d %d %d %d %s\n", p20_samples[i].us, p20_samples[i].raw,
			p20_samples[i].stable, p20_samples[i].debounce, p20_samples[i].state,
			p20_samples[i].channel1, name);
	}
	poststr(r, "</pre>");
}
