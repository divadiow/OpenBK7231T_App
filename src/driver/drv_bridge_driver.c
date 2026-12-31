#include "../new_common.h"
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "drv_local.h"
#include "drv_public.h"
#include "../logging/logging.h"
#include "../hal/hal_pins.h"
#if ENABLE_DRIVER_BRIDGE && !defined(OBK_DISABLE_ALL_DRIVERS)

#include "../quicktick.h"

typedef struct {
    int forward, reverse, channel;
    int remaining;
    uint32_t deadline;
    bool current, sync;
} BRIDGE_CONTROL;

static BRIDGE_CONTROL *br_ctrl;
static int ch_count;
static volatile int bridge_pulse_len = 50;
static bool serial;
static int next_pair;
static bool startup_sync, startup_serial;
// Idle can be preempted by the driver task. Only the hints and command
// values are shared outside the driver lock. No pointer escapes the lock.
#ifdef __GNUC__
#define BR_READ(x) __atomic_load_n(&(x), __ATOMIC_RELAXED)
#define BR_WRITE(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELAXED)
#else
#define BR_READ(x) (x)
#define BR_WRITE(x, v) ((x) = (v))
#endif
static volatile bool armed;
static volatile uint32_t earliest;

// Channel callbacks run outside the driver mutex. Keep their targets independent
// of br_ctrl, which can be freed during stop. PWM-only writes send no callback.
static volatile unsigned char bridge_target[CHANNEL_MAX];

void Bridge_driver_OnChannelChanged(int ch, int value)
{
    if (ch < 0 || ch >= CHANNEL_MAX)
        return;
    BR_WRITE(bridge_target[ch], value != 0);
}

#ifdef WINDOWS
extern int rtos_get_time(void);
static bool fail_next_allocation;
void Bridge_driver_TestFailNextAllocation(void) {
    fail_next_allocation = true;
}
#endif

/**************************************************************************************/
commandResult_t Bridge_Pulse_length(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int pulse_len;
    Tokenizer_TokenizeString(args,0);
    if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 1))
        return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    pulse_len = atoi(Tokenizer_GetArg(0));
    if (pulse_len < 5) pulse_len = 5;
    if (pulse_len > 10000) pulse_len = 10000;
    BR_WRITE(bridge_pulse_len, pulse_len);
    addLogAdv(LOG_INFO, LOG_FEATURE_DRV, "Bridge Pulse Length: %i", pulse_len);
    return CMD_RES_OK;
}

// Explicit one-shot settings for the next start. Reject partial numbers, signs
// and overflow. A typo must never opt a relay into an unsolicited OFF pulse.
static int Bridge_Number(const char *s)
{
    int n = 0;
    if (!s || !*s) return -1;
    while (*s) {
        if (*s < '0' || *s > '9') return -1;
        n = n * 10 + (*s++ - '0');
        if (n > 10000) return -1;
    }
    return n;
}

static commandResult_t Bridge_Startup(const void *context, const char *cmd, const char *args, int flags)
{
    int frames, sync, sequential;
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() != 3) return CMD_RES_BAD_ARGUMENT;
    frames = Bridge_Number(Tokenizer_GetArg(0));
    sync = Bridge_Number(Tokenizer_GetArg(1));
    sequential = Bridge_Number(Tokenizer_GetArg(2));
    if (frames < 5 || sync < 0 || sync > 1 || sequential < 0 || sequential > 1)
        return CMD_RES_BAD_ARGUMENT;
    if (!DRV_Mutex_Take(0)) return CMD_RES_ERROR;
    if (DRV_IsRunning("Bridge")) {
        DRV_Mutex_Free();
        addLogAdv(LOG_WARN, LOG_FEATURE_DRV, "Use BridgeStartup before starting Bridge");
        return CMD_RES_ERROR;
    }
    BR_WRITE(bridge_pulse_len, frames);
    startup_sync = sync;
    startup_serial = sequential;
    DRV_Mutex_Free();
    return CMD_RES_OK;
}

void Bridge_RegisterCommands(void)
{
    //cmddetail:{"name":"BridgeStartup","args":"[Frames] [Sync] [Serial]",
    //cmddetail:"descr":"Before Bridge starts, set pulse length (5..10000 frames), pulse even OFF (0/1) and sequence pairs (0/1) for this run.",
    //cmddetail:"fn":"Bridge_Startup","file":"driver/drv_bridge_driver.c","requires":"ENABLE_DRIVER_BRIDGE",
    //cmddetail:"examples":"BridgeStartup 5 0 1"}
    CMD_RegisterCommand("BridgeStartup", Bridge_Startup, NULL);
}

bool Bridge_Ready(void)
{
    return br_ctrl != NULL;
}

bool Bridge_PreparePinChange(int oldRole, int newRole)
{
    if (oldRole != IOR_BridgeForward && oldRole != IOR_BridgeReverse &&
        newRole != IOR_BridgeForward && newRole != IOR_BridgeReverse)
        return true;
    return Bridge_StopForConfig();
}

bool Bridge_StopForConfig(void)
{
    if (!DRV_IsRunning("Bridge")) return true;
    DRV_StopDriver("Bridge");
    return !DRV_IsRunning("Bridge");
}

static void Bridge_Release(BRIDGE_CONTROL *b)
{
    HAL_PIN_SetOutputValue(b->forward, 0);
    HAL_PIN_SetOutputValue(b->reverse, 0);
    b->remaining = 0;
}

void Bridge_driver_DeInit(void)
{
    int i;
    BR_WRITE(armed, false);
    for (i = 0; i < ch_count; i++)
        Bridge_Release(&br_ctrl[i]);
    if (br_ctrl) os_free(br_ctrl);
    br_ctrl = NULL;
    ch_count = 0;
}

void Bridge_driver_Init(void)
{
    int i, n = 0, reverse = 0;
    int count = PIN_CountPinsWithRole(IOR_BridgeForward);
    int reverseCount = PIN_CountPinsWithRole(IOR_BridgeReverse);
    bool sync = startup_sync;
    BRIDGE_CONTROL *pairs;
    Bridge_driver_DeInit();
    serial = startup_serial;
    startup_sync = startup_serial = false;
    next_pair = 0;
    if (count != reverseCount)
        addLogAdv(LOG_WARN, LOG_FEATURE_DRV, "Bridge pin counts differ");
    if (!count || count > reverseCount || (sync && count != reverseCount))
        goto invalid;
#ifdef WINDOWS
    if (fail_next_allocation) {
        fail_next_allocation = false;
        return;
    }
#endif
    pairs = (BRIDGE_CONTROL *)os_malloc(sizeof(*pairs) * count);
    if (!pairs) {
        addLogAdv(LOG_ERROR, LOG_FEATURE_DRV, "Bridge allocation failed");
        return;
    }
    // Retain GPIO-order pairing and the forward pin's channel.
    for (i = 0; i < PLATFORM_GPIO_MAX; i++) {
        int channel;
        if (PIN_GetPinRoleForPinIndex(i) != IOR_BridgeForward) continue;
        channel = PIN_GetPinChannelForPinIndex(i);
        while (reverse < PLATFORM_GPIO_MAX && PIN_GetPinRoleForPinIndex(reverse) != IOR_BridgeReverse)
            reverse++;
        if (n >= count || channel < 0 || channel >= CHANNEL_MAX || reverse == PLATFORM_GPIO_MAX)
            goto discard;
        if (PIN_GetPinChannelForPinIndex(reverse) != channel) {
            addLogAdv(LOG_WARN, LOG_FEATURE_DRV, "Bridge P%i/P%i channels differ", i, reverse);
            if (sync) goto discard;
        }
        pairs[n].forward = i;
        pairs[n].reverse = reverse++;
        pairs[n].channel = channel;
        pairs[n].current = false;
        pairs[n].sync = sync;
        pairs[n].remaining = 0;
        Bridge_driver_OnChannelChanged(channel, CHANNEL_Get(channel));
        n++;
    }
    if (n != count) goto discard;
    br_ctrl = pairs;
    ch_count = count;
    //cmddetail:{"name":"BridgePulseLength","args":"[Frames]",
    //cmddetail:"descr":"Set the length of subsequent pulses in quick frames (5..10000).",
    //cmddetail:"fn":"Bridge_Pulse_length","file":"driver/drv_bridge_driver.c","requires":"ENABLE_DRIVER_BRIDGE",
    //cmddetail:"examples":""}
    CMD_RegisterCommand("BridgePulseLength", Bridge_Pulse_length, NULL);
    return;
discard:
    os_free(pairs);
invalid:
    addLogAdv(LOG_ERROR, LOG_FEATURE_DRV, "Bridge invalid pin map");
}

static uint32_t Bridge_Now(void)
{
#if defined(WINDOWS) || defined(PLATFORM_BEKEN)
    return rtos_get_time();
#else
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
#endif
}

static void Bridge_Arm(uint32_t deadline)
{
    if (!BR_READ(armed) || (int32_t)(deadline - BR_READ(earliest)) < 0)
        BR_WRITE(earliest, deadline);
    BR_WRITE(armed, true);
}

// Called from idle. The hint avoids taking the driver mutex on every pass.
// Recheck under the lock since a stop/restart can invalidate the whole map.
void Bridge_CheckDeadline(void)
{
    int i;
    uint32_t now;
    if (!BR_READ(armed) || (int32_t)(Bridge_Now() - BR_READ(earliest)) < 0)
        return;
    if (!DRV_Mutex_Take(0))
        return;
    now = Bridge_Now();
    BR_WRITE(armed, false);
    for (i = 0; i < ch_count; i++) {
        BRIDGE_CONTROL *b = &br_ctrl[i];
        if (!b->remaining) continue;
        if ((int32_t)(now - b->deadline) >= 0)
            Bridge_Release(b);
        else
            Bridge_Arm(b->deadline);
    }
    DRV_Mutex_Free();
}

void Bridge_driver_QuickFrame(void)
{
    int i, index = next_pair;
    bool busy = BR_READ(armed);
    BR_WRITE(armed, false);
    for (i = 0; i < ch_count; i++) {
        BRIDGE_CONTROL *b = &br_ctrl[index];
        bool target = BR_READ(bridge_target[b->channel]);
        if (++index == ch_count) index = 0;
        if (b->remaining) {
            if (--b->remaining == 0 || (int32_t)(Bridge_Now() - b->deadline) >= 0)
                Bridge_Release(b);
            else
                Bridge_Arm(b->deadline);
            continue;
        }
        if ((serial && busy) || (!b->sync && target == b->current)) continue;
        b->sync = false;
        b->current = target;
        b->remaining = BR_READ(bridge_pulse_len);
        // Preserve normal frame counting. Allow one frame of clock jitter.
        b->deadline = Bridge_Now() + (b->remaining + 1) * QUICK_TMR_DURATION;
        HAL_PIN_SetOutputValue(target ? b->forward : b->reverse, 1);
        Bridge_Arm(b->deadline);
        if (serial) {
            next_pair = index;
            break;
        }
    }
}
#endif
