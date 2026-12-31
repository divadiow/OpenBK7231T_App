#include "../new_common.h"
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "drv_local.h"
#include "drv_public.h"
#include "../logging/logging.h"
#include "../hal/hal_pins.h"
#if ENABLE_DRIVER_BRIDGE && !defined(OBK_DISABLE_ALL_DRIVERS)

#include "../quicktick.h"
#if PLATFORM_BEKEN
#include "../hal/hal_hwtimer.h"
#endif

typedef struct {
    uint32_t deadline;
    unsigned char forward, reverse, channel;
    bool current, sync, active, cooling;
} BRIDGE_CONTROL;

static BRIDGE_CONTROL *br_ctrl;
static int ch_count;
static volatile int bridge_pulse_len = 50;
static bool serial;
static int next_pair;
static bool restart_delay;
static uint32_t restart_at;
static volatile bool startup_sync, startup_serial;

#ifdef WINDOWS
#define BR_LOCK() ((void)0)
#define BR_UNLOCK() ((void)0)
#define FRAME_TICKS QUICK_TMR_DURATION
#else
// All current embedded Bridge targets are single-core FreeRTOS ports.
#define BR_LOCK() taskENTER_CRITICAL()
#define BR_UNLOCK() taskEXIT_CRITICAL()
#if defined(PLATFORM_BL602)
// quick_timer_thread uses vTaskDelay(25) on BL602.
#define FRAME_TICKS QUICK_TMR_DURATION
#else
#define FRAME_TICKS (QUICK_TMR_DURATION / portTICK_PERIOD_MS)
#endif
#endif

#ifdef __GNUC__
#define BR_READ(x) __atomic_load_n(&(x), __ATOMIC_RELAXED)
#define BR_WRITE(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELAXED)
#else
#define BR_READ(x) (x)
#define BR_WRITE(x, v) ((x) = (v))
#endif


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
    BR_WRITE(startup_sync, sync);
    BR_WRITE(startup_serial, sequential);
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

// Publish the callback and the initial snapshot as one operation. The
// quick tick still holds the driver mutex throughout activation.
bool Bridge_Activate(bool *loaded)
{
    int i;
    if (!br_ctrl) return false;
    BR_LOCK();
    for (i = 0; i < ch_count; i++) {
        int channel = br_ctrl[i].channel;
        Bridge_driver_OnChannelChanged(channel, CHANNEL_Get(channel));
    }
    *loaded = true;
    BR_UNLOCK();
    return true;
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
    BR_WRITE(startup_sync, false);
    BR_WRITE(startup_serial, false);
    if (!DRV_IsRunning("Bridge")) return true;
    DRV_StopDriver("Bridge");
    return !DRV_IsRunning("Bridge");
}

static uint32_t Bridge_Now(void)
{
#ifdef WINDOWS
    return (uint32_t)rtos_get_time();
#else
    return xTaskGetTickCount();
#endif
}

// Only GPIO writes and bounded state updates run in the critical section.
// The worker never keeps a pointer after unlocking. Stop detaches the map
// before freeing it, so a delayed wake cannot write a reassigned pin.
static uint32_t Bridge_Service(uint32_t now, uint32_t stalled)
{
    uint32_t wait = UINT32_MAX;
    int i;
    for (i = 0; i < ch_count; ++i) {
        BRIDGE_CONTROL *b = &br_ctrl[i];
        int32_t left;
        if (!b->active && !b->cooling) continue;
        left = (int32_t)(b->deadline - now);
        if (left <= 0 || (b->active && stalled >= (uint32_t)left)) {
            if (b->cooling) {
                b->cooling = false;
                continue;
            }
            HAL_PIN_SetOutputValue(b->current ? b->forward : b->reverse, 0);
            b->active = false;
            b->cooling = true;
            // Require one full scheduler tick low even at a tick boundary.
            left = 2;
            b->deadline = now + left;
        }
        if ((uint32_t)left < wait) wait = left;
    }
    return wait;
}

#ifdef WINDOWS
void Bridge_CheckDeadline(void) { Bridge_Service(Bridge_Now(), 0); }
#define Bridge_Wake() ((void)0)
#else
static SemaphoreHandle_t wake;
static void Bridge_Wake(void)
{
    if (wake) xSemaphoreGive(wake);
}

static void Bridge_Worker(void *unused)
{
    (void)unused;
    for (;;) {
        uint32_t wait;
        BR_LOCK();
        wait = Bridge_Service(Bridge_Now(), 0);
        BR_UNLOCK();
        xSemaphoreTake(wake, wait == UINT32_MAX ? portMAX_DELAY : wait);
    }
}

// Allocate once on the first valid start. Keep the sleeping worker across
// restarts so a stop never races with task or semaphore destruction.
static bool Bridge_CreateWorker(void)
{
    if (wake) return true;
    wake = xSemaphoreCreateBinary();
    if (!wake) return false;
    if (xTaskCreate(Bridge_Worker, "bridge", 256, NULL, configMAX_PRIORITIES - 2, NULL) == pdPASS)
        return true;
    vSemaphoreDelete(wake);
    wake = NULL;
    return false;
}

#if PLATFORM_BEKEN
static int8_t timer_id = -1;
static volatile bool timer_running;
static volatile uint32_t last_tick, frozen_ticks;

// A successful SDK start does not prove interrupts are arriving. Keep
// the same absolute deadline as a backup even if the driver mutex is busy.
// Stop detaches the map under this same critical section.
void Bridge_CheckDeadline(void)
{
    if (!timer_running) return;
    BR_LOCK();
    if (timer_running) Bridge_Service(Bridge_Now(), 0);
    BR_UNLOCK();
}

static void Bridge_Timer(void *arg)
{
    uint32_t now;
    (void)arg;
    if (!timer_running) return;
    now = xTaskGetTickCountFromISR();
    // Normally use the same deadline as the worker. During scheduler
    // suspension the tick count freezes but timer interrupts continue.
    // Allow two samples for phase jitter. Only expire active pulses,
    // never the low interval before a reversal.
    if (now != last_tick) {
        last_tick = now;
        frozen_ticks = 0;
    } else {
        ++frozen_ticks;
    }
    Bridge_Service(now, frozen_ticks > 2 ? frozen_ticks - 2 : 0);
}

static bool Bridge_CreateCutoff(void)
{
    // Once allocated the sleeping fallback persists across restarts.
    if (wake) return true;
    timer_id = HAL_RequestHWTimer(portTICK_PERIOD_MS * 1000, NULL, Bridge_Timer, NULL);
    if (timer_id < 0) return Bridge_CreateWorker();
    HAL_HWTimerStop(timer_id);
    return true;
}
#else
#define Bridge_CreateCutoff Bridge_CreateWorker
#endif
#endif

void Bridge_driver_DeInit(void)
{
    int i;
    BRIDGE_CONTROL *old;
    BR_LOCK();
#if PLATFORM_BEKEN
    timer_running = false;
    if (timer_id >= 0) {
        HAL_HWTimerDeinit(timer_id);
        timer_id = -1;
    }
#endif
    old = br_ctrl;
    for (i = 0; i < ch_count; ++i) {
        HAL_PIN_SetOutputValue(old[i].forward, 0);
        HAL_PIN_SetOutputValue(old[i].reverse, 0);
        if (old[i].active || old[i].cooling) {
            restart_delay = true;
            restart_at = Bridge_Now() + 2;
        }
    }
    br_ctrl = NULL;
    ch_count = 0;
    BR_UNLOCK();
    if (old) {
        Bridge_Wake();
        os_free(old);
    }
}

void Bridge_driver_Init(void)
{
    int i, n = 0, reverse = 0;
    int count = PIN_CountPinsWithRole(IOR_BridgeForward);
    int reverseCount = PIN_CountPinsWithRole(IOR_BridgeReverse);
    bool sync = BR_READ(startup_sync);
    BRIDGE_CONTROL *pairs;
    Bridge_driver_DeInit();
    serial = BR_READ(startup_serial);
    BR_WRITE(startup_sync, false);
    BR_WRITE(startup_serial, false);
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
        pairs[n].active = pairs[n].cooling = false;
        n++;
    }
    if (n != count) goto discard;
#ifndef WINDOWS
    if (!Bridge_CreateCutoff()) {
        os_free(pairs);
        addLogAdv(LOG_ERROR, LOG_FEATURE_DRV, "Bridge cutoff unavailable");
        return;
    }
#endif
    BR_LOCK();
    br_ctrl = pairs;
    ch_count = count;
    BR_UNLOCK();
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

// Quick ticks can start pulses, never shorten them by counting callbacks.
static bool Bridge_StartPending(void)
{
    int i, index = next_pair;
    bool started = false;
    if (restart_delay) {
        if ((int32_t)(Bridge_Now() - restart_at) < 0) return false;
        restart_delay = false;
    }
    if (serial) {
        for (i = 0; i < ch_count; ++i) {
            if (br_ctrl[i].active || br_ctrl[i].cooling) {
                return false;
            }
        }
    }
    for (i = 0; i < ch_count; ++i) {
        BRIDGE_CONTROL *b = &br_ctrl[index];
        bool target = BR_READ(bridge_target[b->channel]);
        if (++index == ch_count) index = 0;
        if (b->active || b->cooling || (!b->sync && target == b->current)) continue;
#if PLATFORM_BEKEN
        // Arm before the first rising edge. A failed re-enable leaves the
        // request pending for the fallback on the next quick tick.
        if (!timer_running && timer_id >= 0) {
            last_tick = Bridge_Now();
            frozen_ticks = 0;
            if (!HAL_BKTimerStartChecked(timer_id)) {
                HAL_HWTimerDeinit(timer_id);
                timer_id = -1;
                return false;
            }
            timer_running = true;
        }
#endif
        b->sync = false;
        b->current = target;
        b->active = true;
        HAL_PIN_SetOutputValue(target ? b->forward : b->reverse, 1);
        b->deadline = Bridge_Now() + BR_READ(bridge_pulse_len) * FRAME_TICKS;
        started = true;
        if (serial) {
            next_pair = index;
            break;
        }
    }
    return started;
}

void Bridge_driver_QuickFrame(void)
{
    bool started;
#if PLATFORM_BEKEN
    // A failed timer restart followed by allocation failure is latched
    // until stop/start. Never retry task allocation every quick tick.
    if (timer_id < 0 && !wake) return;
#endif
#ifdef WINDOWS
    Bridge_CheckDeadline();
#endif
    BR_LOCK();
    started = Bridge_StartPending();
#if PLATFORM_BEKEN
    if (timer_running && !started) {
        int i;
        for (i = 0; i < ch_count; ++i)
            if (br_ctrl[i].active || br_ctrl[i].cooling) break;
        if (i == ch_count) {
            timer_running = false;
            HAL_HWTimerStop(timer_id);
        }
    }
#endif
    BR_UNLOCK();
#if PLATFORM_BEKEN
    if (timer_id < 0 && !wake && !Bridge_CreateWorker()) {
        addLogAdv(LOG_ERROR, LOG_FEATURE_DRV, "Bridge cutoff failed, restart Bridge");
        return;
    }
#endif
    if (started) Bridge_Wake();
}
#endif
