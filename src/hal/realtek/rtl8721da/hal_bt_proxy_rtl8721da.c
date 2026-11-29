#if PLATFORM_REALTEK_NEW

#include "../../../new_common.h"
#include "../../../new_pins.h"
#include "../../../new_cfg.h"
#include "../../hal_bt_proxy.h"
#include "../../../logging/logging.h"
#include "../../../driver/drv_esphome_api.h"

#if ENABLE_BT_PROXY

#include <string.h>
#include <stdio.h>

#include <bt_api_config.h>
#include <rtk_bt_def.h>
#include <rtk_bt_common.h>
#include <rtk_bt_gap.h>
#include <rtk_bt_le_gap.h>
#include <rtk_bt_gattc.h>
#include <rtk_bt_gatts.h>
#include <rtk_bt_device.h>
#include <semphr.h>

#define DEFAULT_SCAN_INTERVAL     0x520	// 820ms
#define DEFAULT_SCAN_WINDOW       0x520	// 820ms
#define SCAN_TRANSITION_TIMEOUT_MS 2000

typedef struct
{
	bool init_done;
	bool deinit_pending;
	bool scan_active;
	bool scan_requested;
	bool scan_starting;
	bool scan_stopping;
	TickType_t scan_tick;
	bool scan_mode_configured_active;
	bool scan_mode_requested_active;
	bool scan_changed;
	bool scan_mode_applied_active;
	int scan_total_packets;
	int scan_dropped_packets;

	//QueueHandle_t cmd_queue;
	TaskHandle_t task_handle;
} hal_bt_state_t;

#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
static rtk_bt_le_ext_scan_param_t scan_param =
{
	.own_addr_type = RTK_BT_LE_ADDR_TYPE_PUBLIC,
	.phys = { true, true },
	.type = { RTK_BT_LE_SCAN_TYPE_PASSIVE, RTK_BT_LE_SCAN_TYPE_PASSIVE },
	.interval = { DEFAULT_SCAN_INTERVAL, DEFAULT_SCAN_INTERVAL },
	.window = { DEFAULT_SCAN_WINDOW, DEFAULT_SCAN_WINDOW },
	.duration = 0,
	.period = 0,
	.filter_policy = RTK_BT_LE_SCAN_FILTER_ALLOW_ALL,
	.duplicate_opt = RTK_BT_LE_SCAN_DUPLICATE_DISABLE,
};
#else
static rtk_bt_le_scan_param_t scan_param =
{
	.type = RTK_BT_LE_SCAN_TYPE_PASSIVE,
	.interval = DEFAULT_SCAN_INTERVAL,
	.window = DEFAULT_SCAN_WINDOW,
	.own_addr_type = RTK_BT_LE_ADDR_TYPE_PUBLIC,
	.filter_policy = RTK_BT_LE_SCAN_FILTER_ALLOW_ALL,
	.duplicate_opt = RTK_BT_LE_SCAN_DUPLICATE_DISABLE,
};
#endif

extern void WiFI_GetMacAddress(char* mac);
static hal_bt_state_t g_bt_proxy = { 0 };
static SemaphoreHandle_t g_scan_mutex;
static StaticSemaphore_t g_scan_mutex_storage;

static bool scan_lock(void)
{
	if(!g_scan_mutex)
	{
		taskENTER_CRITICAL();
		if(!g_scan_mutex) g_scan_mutex = xSemaphoreCreateRecursiveMutexStatic(&g_scan_mutex_storage);
		taskEXIT_CRITICAL();
	}
	return xSemaphoreTakeRecursive(g_scan_mutex, portMAX_DELAY) == pdTRUE;
}

static void scan_unlock(void)
{
	xSemaphoreGiveRecursive(g_scan_mutex);
}

#if PLATFORM_RTL8721DA && RTK_BLE_ISO_SUPPORT

uint16_t bt_stack_le_iso_act_handle(rtk_bt_cmd_t* p_cmd)
{
	bt_stack_pending_cmd_delete(p_cmd);
	p_cmd->ret = 1;
	osif_sem_give(p_cmd->psem);
	return 1;
}
uint16_t bt_stack_le_iso_init(void* p_conf)
{
	return RTK_BT_FAIL;
}

void bt_stack_le_iso_deinit(void)
{ }

#endif

static bool hal_bt_scan_mode_desired(void)
{
	return g_bt_proxy.scan_mode_requested_active;
}

static uint16_t hal_bt_scan_set_params(void)
{
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	uint16_t cause = rtk_bt_le_gap_set_ext_scan_param(&scan_param);
#else
	uint16_t cause = rtk_bt_le_gap_set_scan_param(&scan_param);
#endif
	if(!cause)
	{
		g_bt_proxy.scan_mode_applied_active = hal_bt_scan_mode_desired();
		g_bt_proxy.scan_changed = false;
	}
	return cause;
}

static void hal_bt_scan_update(void)
{
	if(!g_bt_proxy.init_done || g_bt_proxy.scan_starting || g_bt_proxy.scan_stopping) return;
	if(g_bt_proxy.scan_active && (!g_bt_proxy.scan_requested || g_bt_proxy.scan_changed))
	{
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
		uint16_t cause = rtk_bt_le_gap_stop_ext_scan();
#else
		uint16_t cause = rtk_bt_le_gap_stop_scan();
#endif
		if(!cause)
		{
			g_bt_proxy.scan_stopping = true;
			g_bt_proxy.scan_tick = xTaskGetTickCount();
		}
		else ADDLOG_INFO(LOG_FEATURE_GENERAL, "Scan stop error %d", cause);
		return;
	}
	if(g_bt_proxy.scan_active) return;
	uint16_t cause = 0;
	if(g_bt_proxy.scan_changed || hal_bt_scan_mode_desired() != g_bt_proxy.scan_mode_applied_active)
		cause = hal_bt_scan_set_params();
	if(!cause && g_bt_proxy.scan_requested)
	{
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
		cause = rtk_bt_le_gap_start_ext_scan();
#else
		cause = rtk_bt_le_gap_start_scan();
#endif
		if(!cause)
		{
			g_bt_proxy.scan_starting = true;
			g_bt_proxy.scan_tick = xTaskGetTickCount();
		}
	}
	if(cause) ADDLOG_INFO(LOG_FEATURE_GENERAL, "Scan update error %d", cause);
}

static rtk_bt_evt_cb_ret_t hal_bt_gap_callback(uint8_t evt_code, void* param, uint32_t len)
{
	(void)len;
	if(evt_code == RTK_BT_LE_GAP_EVT_SCAN_START_IND)
	{
		rtk_bt_le_scan_start_ind_t* ind = (rtk_bt_le_scan_start_ind_t*)param;
		if(!scan_lock()) return RTK_BT_EVT_CB_OK;
		if(g_bt_proxy.init_done && g_bt_proxy.scan_starting)
		{
			g_bt_proxy.scan_starting = false;
			g_bt_proxy.scan_active = ind->err == 0;
			if(!ind->err) hal_bt_scan_update();
		}
		scan_unlock();
		return RTK_BT_EVT_CB_OK;
	}
	if(evt_code == RTK_BT_LE_GAP_EVT_SCAN_STOP_IND)
	{
		rtk_bt_le_scan_stop_ind_t* ind = (rtk_bt_le_scan_stop_ind_t*)param;
		if(!scan_lock()) return RTK_BT_EVT_CB_OK;
		if(g_bt_proxy.init_done && (g_bt_proxy.scan_stopping || g_bt_proxy.scan_active))
		{
			g_bt_proxy.scan_stopping = false;
			g_bt_proxy.scan_active = ind->err != 0;
			if(!ind->err) hal_bt_scan_update();
		}
		scan_unlock();
		return RTK_BT_EVT_CB_OK;
	}
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	if(evt_code == RTK_BT_LE_GAP_EVT_EXT_SCAN_RES_IND)
	{
		rtk_bt_le_ext_scan_res_ind_t* scan_res_ind = (rtk_bt_le_ext_scan_res_ind_t*)param;
		g_bt_proxy.scan_total_packets++;
		if(!ESPHome_API_PassScanResult(scan_res_ind->addr.addr_val, scan_res_ind->rssi, scan_res_ind->evt_type, scan_res_ind->data, scan_res_ind->len))
		{
			g_bt_proxy.scan_dropped_packets++;
		}
	}
#else
	if(evt_code == RTK_BT_LE_GAP_EVT_SCAN_RES_IND)
	{
		rtk_bt_le_scan_res_ind_t* scan_res_ind = (rtk_bt_le_scan_res_ind_t*)param;

		g_bt_proxy.scan_total_packets++;
		if(!ESPHome_API_PassScanResult(scan_res_ind->adv_report.addr.addr_val, scan_res_ind->adv_report.rssi, scan_res_ind->adv_report.evt_type, scan_res_ind->adv_report.data, scan_res_ind->adv_report.len))
		{
			g_bt_proxy.scan_dropped_packets++;
		}
	}
#endif
	return RTK_BT_EVT_CB_OK;
}

void HAL_BTProxy_StartScan()
{
	if(!scan_lock()) return;
	if(g_bt_proxy.init_done)
	{
		g_bt_proxy.scan_requested = true;
		hal_bt_scan_update();
	}
	scan_unlock();
}

void HAL_BTProxy_StopScan()
{
	if(!scan_lock()) return;
	g_bt_proxy.scan_requested = false;
	hal_bt_scan_update();
	scan_unlock();
}

void HAL_BTProxy_Init(void)
{
	if(!scan_lock()) return;
	if(g_bt_proxy.deinit_pending)
	{
		scan_unlock();
		return;
	}
	if(g_bt_proxy.init_done)
	{
		rtk_bt_evt_register_callback(RTK_BT_LE_GP_GAP, hal_bt_gap_callback);
		scan_unlock();
		return;
	}
	rtk_bt_app_conf_t bt_app_conf = { 0 };
	bt_app_conf.app_profile_support = RTK_BT_PROFILE_GATTC;
	bt_app_conf.mtu_size = 180;
	bt_app_conf.master_init_mtu_req = true;
	bt_app_conf.slave_init_mtu_req = false;
	bt_app_conf.prefer_all_phy = RTK_BT_LE_PHYS_PREFER_ALL;
	bt_app_conf.prefer_tx_phy = RTK_BT_LE_PHYS_PREFER_1M | RTK_BT_LE_PHYS_PREFER_2M | RTK_BT_LE_PHYS_PREFER_CODED;
	bt_app_conf.prefer_rx_phy = RTK_BT_LE_PHYS_PREFER_1M | RTK_BT_LE_PHYS_PREFER_2M | RTK_BT_LE_PHYS_PREFER_CODED;
	bt_app_conf.max_tx_octets = 0x40;
	bt_app_conf.max_tx_time = 0x200;
	bt_app_conf.user_def_service = false;
	bt_app_conf.cccd_not_check = false;
	uint16_t cause = rtk_bt_enable(&bt_app_conf);
	if(cause)
	{
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: init failed, cause %d", cause);
		scan_unlock();
		return;
	}
	cause = rtk_bt_evt_register_callback(RTK_BT_LE_GP_GAP, hal_bt_gap_callback);
	if(cause)
	{
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: callback registration failed, cause %d", cause);
		g_bt_proxy.deinit_pending = true;
		scan_unlock();
		rtk_bt_disable();
		if(scan_lock())
		{
			g_bt_proxy.deinit_pending = false;
			scan_unlock();
		}
		return;
	}

	g_bt_proxy.scan_changed = hal_bt_scan_set_params() != 0;
	g_bt_proxy.init_done = true;
	scan_unlock();
}

void HAL_BTProxy_Deinit(void)
{
	if(!scan_lock()) return;
	if(!g_bt_proxy.init_done)
	{
		scan_unlock();
		return;
	}

	g_bt_proxy.init_done = false;
	g_bt_proxy.deinit_pending = true;
	g_bt_proxy.scan_active = false;
	g_bt_proxy.scan_starting = false;
	g_bt_proxy.scan_stopping = false;
	g_bt_proxy.scan_requested = false;
	scan_unlock();

	rtk_bt_evt_unregister_callback(RTK_BT_LE_GP_GAP);
	rtk_bt_disable();
	if(scan_lock())
	{
		g_bt_proxy.deinit_pending = false;
		scan_unlock();
	}
}

void HAL_BTProxy_GetMAC(uint8_t* mac)
{
	rtk_bt_le_addr_t bd_addr = { (rtk_bt_le_addr_type_t)0, {0} };
	rtk_bt_le_gap_get_bd_addr(&bd_addr);
	for(int i = 0; i < 6; i++) mac[i] = bd_addr.addr_val[5 - i];
	uint8_t zero_mac[6] = { 0 };
	uint8_t ff_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	if(memcmp(mac, zero_mac, 6) == 0 || memcmp(mac, ff_mac, 6) == 0)
	{
		WiFI_GetMacAddress((char*)mac);
	}
}

static void hal_bt_scan_request_mode(bool active)
{
	if(g_bt_proxy.scan_mode_requested_active == active) return;
	g_bt_proxy.scan_mode_requested_active = active;
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	scan_param.type[0] = active ? RTK_BT_LE_SCAN_TYPE_ACTIVE : RTK_BT_LE_SCAN_TYPE_PASSIVE;
	scan_param.type[1] = scan_param.type[0];
#else
	scan_param.type = active ? RTK_BT_LE_SCAN_TYPE_ACTIVE : RTK_BT_LE_SCAN_TYPE_PASSIVE;
#endif
	g_bt_proxy.scan_changed = true;
	hal_bt_scan_update();
}

void HAL_BTProxy_SetScanMode(bool isActive)
{
	if(!scan_lock()) return;
	g_bt_proxy.scan_mode_configured_active = isActive;
	hal_bt_scan_request_mode(isActive);
	scan_unlock();
}

void HAL_BTProxy_SetScanModeOverride(bool isActive)
{
	if(!scan_lock()) return;
	if(g_bt_proxy.init_done) hal_bt_scan_request_mode(isActive);
	scan_unlock();
}

bool HAL_BTProxy_GetScanMode(void)
{
	return g_bt_proxy.scan_mode_applied_active;
}

bool HAL_BTProxy_GetScannerState(bt_proxy_scanner_state_t* state)
{
	if(!state) return true;
	if(!g_scan_mutex || xSemaphoreTakeRecursive(g_scan_mutex, 0) != pdTRUE) return false;
	state->active = (g_bt_proxy.scan_active || g_bt_proxy.scan_starting || g_bt_proxy.scan_stopping) ?
		g_bt_proxy.scan_mode_applied_active : hal_bt_scan_mode_desired();
	state->configured_active = g_bt_proxy.scan_mode_configured_active;
	if(g_bt_proxy.scan_stopping) state->state = BT_PROXY_SCAN_STOPPING;
	else if(g_bt_proxy.scan_active) state->state = BT_PROXY_SCAN_ACTIVE;
	else if(g_bt_proxy.scan_starting) state->state = BT_PROXY_SCAN_STARTING;
	else if(g_bt_proxy.scan_requested && g_bt_proxy.init_done) state->state = BT_PROXY_SCAN_FAILED;
	else state->state = BT_PROXY_SCAN_IDLE;
	scan_unlock();
	return true;
}

void HAL_BTProxy_SetWindowInterval(uint16_t window, uint16_t interval)
{
	if(!scan_lock()) return;
	// convert from ms
	uint16_t scan_interval = (uint16_t)((interval * 16) / 10);
	uint16_t scan_window = (uint16_t)((window * 16) / 10);
	
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	scan_param.window[0] = scan_window;
	scan_param.interval[0] = scan_interval;
	scan_param.window[1] = scan_window;
	scan_param.interval[1] = scan_interval;
#else
	scan_param.window = scan_window;
	scan_param.interval = scan_interval;
#endif
	g_bt_proxy.scan_changed = true;
	hal_bt_scan_update();
	scan_unlock();
}

void HAL_BTProxy_FilterDuplicates(bool isActive)
{
	if(!scan_lock()) return;
	uint8_t duplicate_opt = isActive ? RTK_BT_LE_SCAN_DUPLICATE_ENABLE : RTK_BT_LE_SCAN_DUPLICATE_DISABLE;
	if(scan_param.duplicate_opt != duplicate_opt)
	{
		scan_param.duplicate_opt = duplicate_opt;
		g_bt_proxy.scan_changed = true;
		hal_bt_scan_update();
	}
	scan_unlock();
}

bool HAL_BTProxy_IsInit(void)
{
	return g_bt_proxy.init_done;
}

void HAL_BTProxy_OnEverySecond(void)
{
	if(!g_scan_mutex || xSemaphoreTakeRecursive(g_scan_mutex, 0) != pdTRUE) return;
	if(g_bt_proxy.init_done && (g_bt_proxy.scan_starting || g_bt_proxy.scan_stopping) &&
		xTaskGetTickCount() - g_bt_proxy.scan_tick >= pdMS_TO_TICKS(SCAN_TRANSITION_TIMEOUT_MS))
	{
		// Reconcile with the controller if a transition indication was lost.
		rtk_bt_le_gap_dev_state_t state;
		if(!rtk_bt_le_gap_get_dev_state(&state) &&
			(state.gap_scan_state == RTK_BT_LE_SCAN_STATE_IDLE ||
			 state.gap_scan_state == RTK_BT_LE_SCAN_STATE_SCANNING))
		{
			g_bt_proxy.scan_active = state.gap_scan_state == RTK_BT_LE_SCAN_STATE_SCANNING;
			g_bt_proxy.scan_starting = false;
			g_bt_proxy.scan_stopping = false;
		}
	}
	hal_bt_scan_update();
	scan_unlock();
}

int HAL_BTProxy_GetScanStats(int* init_done, int* scan_active, int* total_packets, int* dropped_packets)
{
	if(init_done) *init_done = g_bt_proxy.init_done;
	if(scan_active) *scan_active = g_bt_proxy.scan_active;
	if(total_packets) *total_packets = g_bt_proxy.scan_total_packets;
	if(dropped_packets) *dropped_packets = g_bt_proxy.scan_dropped_packets;
	return 1;
}

#endif

#endif
