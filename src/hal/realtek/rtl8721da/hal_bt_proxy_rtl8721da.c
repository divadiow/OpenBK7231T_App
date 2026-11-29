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
#include <rtk_bt_att_defs.h>
#include <semphr.h>
#include <rtk_bt_gatts.h>
#include <rtk_bt_device.h>

#define DEFAULT_SCAN_INTERVAL     0x520	// 820ms
#define DEFAULT_SCAN_WINDOW       0x520	// 820ms

typedef struct
{
	bool init_done;
	bool stopping;
	bool scan_wanted;
	bool scan_changed;
	bool scan_configured_active;
	bool scan_applied_active;
	bt_proxy_scan_state_t scan_state;
	TickType_t scan_tick;
	int scan_total_packets;
	int scan_dropped_packets;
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

static SemaphoreHandle_t g_bt_mutex;
static StaticSemaphore_t g_bt_mutex_storage;

static bool bt_lock(void)
{
	if(!g_bt_mutex)
	{
		taskENTER_CRITICAL();
		if(!g_bt_mutex) g_bt_mutex = xSemaphoreCreateRecursiveMutexStatic(&g_bt_mutex_storage);
		taskEXIT_CRITICAL();
	}
	return xSemaphoreTakeRecursive(g_bt_mutex, portMAX_DELAY) == pdTRUE;
}

static void bt_unlock(void)
{
	xSemaphoreGiveRecursive(g_bt_mutex);
}

static void scan_update(void);

static bool scan_mode_active(void)
{
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	return scan_param.type[0] == RTK_BT_LE_SCAN_TYPE_ACTIVE;
#else
	return scan_param.type == RTK_BT_LE_SCAN_TYPE_ACTIVE;
#endif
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

#if ENABLE_BT_PROXY_GATT
// ===========================================================================
// Active connections
//
// The SDK event task handles GAP/GATTC callbacks and queued proxy commands.
// g_bt_mutex excludes init/deinit and scan commands while an event runs.
// ===========================================================================

#define OBK_GATTC_CMD_EVT           RTK_BT_GATTC_EVT_MAX
#define OBK_GATTC_PROFILE_ID        0 // SDK general client, including raw CCCD writes
#define LINK_QUEUE_LEN              8
#define DISC_MAX_SERVICES           16
#define DISC_MAX_CHARS              32
#define DISC_MAX_DESCS              40
#define CONNECT_TIMEOUT_MS          20000
#define MTU_WAIT_MS                 2000
#define OP_TIMEOUT_MS               10000
#define OBK_ATT_ERR_UNLIKELY        0x0e

_Static_assert(OBK_GATTC_CMD_EVT < 31, "RTK event code must fit the SDK callback mask");
_Static_assert(BT_PROXY_GATT_MAX_LINKS <= RTK_BLE_GAP_MAX_LINKS, "Too many GATT links");

typedef enum
{
	GATT_CMD_CONNECT,
	GATT_CMD_DISCONNECT,
	GATT_CMD_DISCONNECT_ALL,
	GATT_CMD_SERVICES,
	GATT_CMD_READ,
	GATT_CMD_WRITE,
	GATT_CMD_NOTIFY,
	GATT_CMD_TICK,
	GATT_CMD_STATUS,
} gatt_cmd_type_t;

typedef struct
{
	uint8_t type;
	uint8_t bd[6];
	uint8_t addr_type;
	bool response;
	uint16_t handle;
	uint16_t len;
	uint8_t data[];
} gatt_cmd_t;

typedef enum
{
	LINK_FREE,
	LINK_WAIT_SCAN,
	LINK_CONNECTING,
	LINK_CANCELING,
	LINK_WAIT_MTU,
	LINK_CONNECTED,
	LINK_DISCONNECTING,
} link_state_t;

typedef struct
{
	link_state_t state;
	uint64_t address;
	rtk_bt_le_addr_t peer;
	uint16_t conn_handle;
	uint16_t mtu;
	TickType_t state_tick;
	gatt_cmd_t* active;
	gatt_cmd_t* queue[LINK_QUEUE_LEN];
	uint8_t q_head;
	uint8_t q_count;
	bool read_received;
} gatt_link_t;

typedef struct
{
	uint8_t uuid[16];
	uint16_t start;
	uint16_t end;
} disc_service_t;

typedef struct
{
	gatt_link_t* link;
	rtk_bt_gattc_discover_type_t phase;
	bool overflow;
	uint8_t n_svcs;
	uint8_t cur;
	disc_service_t svcs[DISC_MAX_SERVICES];
	uint8_t n_chars;
	bt_gatt_char_t chars[DISC_MAX_CHARS];
	uint8_t n_descs;
	bt_gatt_desc_t descs[DISC_MAX_DESCS];
} disc_ws_t;

static gatt_link_t g_links[BT_PROXY_GATT_MAX_LINKS];
static gatt_link_t* g_connecting;
static disc_ws_t g_disc;

static void link_kick_all(void);

static uint64_t bd_to_addr(const uint8_t* bd)
{
	uint64_t address = 0;
	for(int i = 5; i >= 0; i--) address = (address << 8) | bd[i];
	return address;
}

static gatt_link_t* link_by_addr(uint64_t address)
{
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		if(g_links[i].state != LINK_FREE && g_links[i].address == address) return &g_links[i];
	}
	return NULL;
}

static gatt_link_t* link_by_conn(uint16_t conn_handle)
{
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		if(l->state >= LINK_WAIT_MTU && l->conn_handle == conn_handle) return l;
	}
	return NULL;
}

static void link_set_state(gatt_link_t* l, link_state_t state)
{
	l->state = state;
	l->state_tick = xTaskGetTickCount();
}

static bool link_timed_out(gatt_link_t* l, unsigned timeout_ms)
{
	return xTaskGetTickCount() - l->state_tick >= pdMS_TO_TICKS(timeout_ms);
}

static void link_op_done(gatt_link_t* l)
{
	if(l->active) vPortFree(l->active);
	l->active = NULL;
}

static void link_reset(gatt_link_t* l)
{
	if(g_disc.link == l) g_disc.link = NULL;
	if(g_connecting == l) g_connecting = NULL;
	link_op_done(l);
	while(l->q_count)
	{
		vPortFree(l->queue[l->q_head]);
		l->q_head = (l->q_head + 1) % LINK_QUEUE_LEN;
		l->q_count--;
	}
	memset(l, 0, sizeof(*l));
}

static void link_closed(gatt_link_t* l, uint16_t cause)
{
	uint64_t address = l->address;
	link_reset(l);
	ESPHome_API_BT_OnConnection(address, false, 0, cause);
	ESPHome_API_BT_OnConnectionsFreeChanged();
	link_kick_all();
	scan_update();
}

static void link_ready(gatt_link_t* l)
{
	link_set_state(l, LINK_CONNECTED);
	ESPHome_API_BT_OnConnection(l->address, true, l->mtu, 0);
}

// ---------------------------------------------------------------------------
// Service discovery state machine
// ---------------------------------------------------------------------------
static bool uuid_copy(uint8_t* out, const uint8_t* uuid, uint8_t type)
{
	static const uint8_t base[16] = {
		0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
	};
	if(type == BT_UUID_TYPE_128) memcpy(out, uuid, 16);
	else if(type == BT_UUID_TYPE_16)
	{
		memcpy(out, base, 16);
		memcpy(out + 12, uuid, 2);
	}
	else return false;
	return true;
}

static uint16_t disc_start(gatt_link_t* l, rtk_bt_gattc_discover_type_t phase, uint16_t start, uint16_t end)
{
	rtk_bt_gattc_discover_param_t p = {
		.profile_id = OBK_GATTC_PROFILE_ID,
		.conn_handle = l->conn_handle,
		.type = phase,
	};
	g_disc.phase = phase;
	if(phase == RTK_BT_GATT_DISCOVER_CHARACTERISTIC_ALL)
	{
		p.disc_char_all.start_handle = start;
		p.disc_char_all.end_handle = end;
	}
	else if(phase == RTK_BT_GATT_DISCOVER_DESCRIPTORS_ALL)
	{
		p.disc_descriptor.start_handle = start;
		p.disc_descriptor.end_handle = end;
	}
	link_set_state(l, LINK_CONNECTED);
	return rtk_bt_gattc_discover(&p);
}

static void disc_finish(gatt_link_t* l, bool ok)
{
	if(ok) ESPHome_API_BT_OnServicesDone(l->address);
	else ESPHome_API_BT_OnError(l->address, 0, OBK_ATT_ERR_UNLIKELY);
	g_disc.link = NULL;
	link_op_done(l);
	link_kick_all();
}

static void disc_next_service(gatt_link_t* l)
{
	if(g_disc.cur == g_disc.n_svcs)
	{
		disc_finish(l, true);
		return;
	}
	disc_service_t* s = &g_disc.svcs[g_disc.cur];
	g_disc.n_chars = 0;
	g_disc.n_descs = 0;
	if(disc_start(l, RTK_BT_GATT_DISCOVER_CHARACTERISTIC_ALL, s->start, s->end))
		disc_finish(l, false);
}

static void disc_emit_current(gatt_link_t* l)
{
	disc_service_t* s = &g_disc.svcs[g_disc.cur];
	bt_gatt_service_t svc = {
		.handle = s->start, .end_handle = s->end,
		.char_count = g_disc.n_chars, .chars = g_disc.chars, .descs = g_disc.descs,
	};
	memcpy(svc.uuid, s->uuid, sizeof(svc.uuid));
	ESPHome_API_BT_OnService(l->address, &svc);
	g_disc.cur++;
	disc_next_service(l);
}

static bool disc_append(const rtk_bt_gattc_discover_ind_t* r)
{
	switch(g_disc.phase)
	{
		case RTK_BT_GATT_DISCOVER_PRIMARY_ALL:
		{
			if(g_disc.n_svcs == DISC_MAX_SERVICES) return false;
			const struct disc_primary_all_per_param* p = &r->disc_primary_all_per;
			disc_service_t* s = &g_disc.svcs[g_disc.n_svcs++];
			s->start = p->start_handle;
			s->end = p->end_handle;
			return uuid_copy(s->uuid, p->uuid, p->uuid_type);
		}
		case RTK_BT_GATT_DISCOVER_CHARACTERISTIC_ALL:
		{
			if(g_disc.n_chars == DISC_MAX_CHARS) return false;
			const struct disc_char_all_per_param* p = &r->disc_char_all_per;
			bt_gatt_char_t* c = &g_disc.chars[g_disc.n_chars++];
			memset(c, 0, sizeof(*c));
			c->decl_handle = p->handle;
			c->handle = p->value_handle;
			c->properties = p->properties;
			return uuid_copy(c->uuid, p->uuid, p->uuid_type);
		}
		case RTK_BT_GATT_DISCOVER_DESCRIPTORS_ALL:
		{
			const struct disc_descriptor_per_param* p = &r->disc_descriptor_per;
			// Find Information returns attributes in handle order, including
			// declarations and values. Only keep descriptors of known chars.
			if(p->uuid_type == BT_UUID_TYPE_16 && p->uuid[1] == 0x28 && p->uuid[0] <= 3) return true;
			bt_gatt_char_t* owner = NULL;
			for(int i = 0; i < g_disc.n_chars; i++)
			{
				bt_gatt_char_t* c = &g_disc.chars[i];
				if(p->handle < c->decl_handle) break;
				if(p->handle <= c->handle) return true;
				owner = c;
			}
			if(!owner) return true;
			if(g_disc.n_descs == DISC_MAX_DESCS) return false;
			if(!owner->desc_count) owner->desc_first = g_disc.n_descs;
			owner->desc_count++;
			bt_gatt_desc_t* d = &g_disc.descs[g_disc.n_descs++];
			d->handle = p->handle;
			return uuid_copy(d->uuid, p->uuid, p->uuid_type);
		}
		default:
			return false;
	}
}

static void disc_on_result(const rtk_bt_gattc_discover_ind_t* r)
{
	gatt_link_t* l = g_disc.link;
	if(!l || l->state != LINK_CONNECTED || l->conn_handle != r->conn_handle ||
		r->profile_id != OBK_GATTC_PROFILE_ID || r->type != g_disc.phase) return;

	if(r->status == RTK_BT_STATUS_CONTINUE)
	{
		if(!g_disc.overflow && !disc_append(r)) g_disc.overflow = true;
		return;
	}
	if(r->status != RTK_BT_STATUS_DONE || g_disc.overflow)
	{
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: discovery failed, phase %d, cause %d, overflow %d",
			g_disc.phase, r->err_code, g_disc.overflow);
		disc_finish(l, false);
		return;
	}
	if(g_disc.phase == RTK_BT_GATT_DISCOVER_PRIMARY_ALL)
	{
		disc_next_service(l);
		return;
	}
	if(g_disc.phase == RTK_BT_GATT_DISCOVER_CHARACTERISTIC_ALL && g_disc.n_chars)
	{
		uint16_t first = g_disc.chars[0].handle;
		uint16_t end = g_disc.svcs[g_disc.cur].end;
		if(first < end)
		{
			if(disc_start(l, RTK_BT_GATT_DISCOVER_DESCRIPTORS_ALL, first + 1, end))
				disc_finish(l, false);
			return;
		}
	}
	disc_emit_current(l);
}

// ---------------------------------------------------------------------------
// Per-link operation queue (one outstanding ATT request per link)
// ---------------------------------------------------------------------------
static void link_kick(gatt_link_t* l)
{
	while(l->state == LINK_CONNECTED && !l->active && l->q_count)
	{
		gatt_cmd_t* c = l->queue[l->q_head];
		if(c->type == GATT_CMD_SERVICES && g_disc.link) return;
		l->q_head = (l->q_head + 1) % LINK_QUEUE_LEN;
		l->q_count--;
		l->active = c;
		link_set_state(l, LINK_CONNECTED);

		uint16_t cause;
		if(c->type == GATT_CMD_SERVICES)
		{
			g_disc.link = l;
			g_disc.overflow = false;
			g_disc.n_svcs = 0;
			g_disc.cur = 0;
			cause = disc_start(l, RTK_BT_GATT_DISCOVER_PRIMARY_ALL, 0, 0);
			if(cause) g_disc.link = NULL;
		}
		else if(c->type == GATT_CMD_READ)
		{
			l->read_received = false;
			rtk_bt_gattc_read_param_t p = {
				.profile_id = OBK_GATTC_PROFILE_ID, .conn_handle = l->conn_handle,
				.type = RTK_BT_GATT_CHAR_READ_BY_HANDLE, .by_handle.handle = c->handle,
			};
			cause = rtk_bt_gattc_read(&p);
		}
		else
		{
			rtk_bt_gattc_write_param_t p = {
				.profile_id = OBK_GATTC_PROFILE_ID, .conn_handle = l->conn_handle,
				.type = c->response ? RTK_BT_GATT_CHAR_WRITE_REQ : RTK_BT_GATT_CHAR_WRITE_NO_RSP,
				.handle = c->handle, .length = c->len, .data = c->data,
			};
			cause = rtk_bt_gattc_write(&p);
		}
		if(!cause) return;
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: GATT op %d on 0x%04X failed, cause %d", c->type, c->handle, cause);
		ESPHome_API_BT_OnError(l->address, c->handle, OBK_ATT_ERR_UNLIKELY);
		link_op_done(l);
	}
}

static void link_kick_all(void)
{
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++) link_kick(&g_links[i]);
}

static void gatt_do_connect(gatt_link_t* l)
{
	rtk_bt_le_create_conn_param_t p = {
		.scan_interval = 0x60, .scan_window = 0x30,
		.filter_policy = RTK_BT_LE_CONN_FILTER_WITHOUT_WHITELIST,
		.peer_addr = l->peer, .own_addr_type = RTK_BT_LE_ADDR_TYPE_PUBLIC,
		.conn_interval_min = 24, .conn_interval_max = 40, .supv_timeout = 400,
		.scan_timeout = 1000,
	};
	link_set_state(l, LINK_CONNECTING);
	uint16_t cause = rtk_bt_le_gap_connect(&p);
	if(cause) link_closed(l, cause);
}

static void gatt_do_disconnect(gatt_link_t* l)
{
	if(l->state == LINK_WAIT_SCAN) link_closed(l, 0);
	else if(l->state == LINK_CONNECTING)
	{
		rtk_bt_le_gap_connect_cancel(&l->peer);
		link_set_state(l, LINK_CANCELING);
	}
	else if(l->state == LINK_WAIT_MTU || l->state == LINK_CONNECTED)
	{
		uint16_t cause = rtk_bt_le_gap_disconnect(l->conn_handle);
		if(cause == RTK_BT_ERR_PARAM_INVALID || cause == RTK_BT_ERR_NO_CONNECTION)
			link_closed(l, 0);
		else if(cause)
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: disconnect failed, cause %d", cause);
		}
		else link_set_state(l, LINK_DISCONNECTING);
	}
}

static void gatt_connect(const gatt_cmd_t* c, uint64_t address)
{
	gatt_link_t* l = link_by_addr(address);
	if(l && l->state == LINK_CONNECTED)
	{
		ESPHome_API_BT_OnConnection(address, true, l->mtu, 0);
		return;
	}
	if(l && (l->state == LINK_WAIT_SCAN || l->state == LINK_CONNECTING || l->state == LINK_WAIT_MTU)) return;
	if(!l && !g_connecting)
	{
		for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
		{
			l = &g_links[i];
			if(l->state != LINK_FREE) continue;
			l->address = address;
			l->peer.type = (rtk_bt_le_addr_type_t)c->addr_type;
			memcpy(l->peer.addr_val, c->bd, sizeof(c->bd));
			l->mtu = 23;
			g_connecting = l;
			link_set_state(l, LINK_WAIT_SCAN);
			ESPHome_API_BT_OnConnectionsFreeChanged();
			scan_update();
			return;
		}
	}
	ESPHome_API_BT_OnConnection(address, false, 0, 0x0b);
}

static void gatt_on_connect(const rtk_bt_le_conn_ind_t* r)
{
	gatt_link_t* l = g_connecting;
	// The SDK supplies no peer address on a failed initiation.
	if(r->err)
	{
		if(l && l->state != LINK_WAIT_SCAN)
		{
			uint16_t cause = r->err == RTK_BT_ERR_CREATE_CONN_TIMEOUT ? 0x08 : r->err;
			link_closed(l, l->state == LINK_CANCELING ? 0 : cause);
		}
		return;
	}
	if(r->role != RTK_BT_LE_ROLE_MASTER) return;
	if(!l || l->state == LINK_WAIT_SCAN || memcmp(l->peer.addr_val, r->peer_addr.addr_val, sizeof(l->peer.addr_val)))
	{
		rtk_bt_le_gap_disconnect(r->conn_handle);
		return;
	}
	// A dropped disconnect indication can leave a previous handle assigned.
	gatt_link_t* old = link_by_conn(r->conn_handle);
	if(old) link_closed(old, 0);
	bool canceled = l->state == LINK_CANCELING;
	g_connecting = NULL;
	l->conn_handle = r->conn_handle;
	link_set_state(l, LINK_WAIT_MTU);
	if(canceled) gatt_do_disconnect(l);
	scan_update();
}

static void gatt_tick(void)
{
	bool tracked = false;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		if(g_links[i].state >= LINK_WAIT_MTU) tracked = true;
	}
	// The SDK can drop disconnect indications when its event queue fills.
	rtk_bt_le_get_active_conn_t active;
	bool have_active = tracked && !rtk_bt_le_gap_get_active_conn(&active);
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		if(have_active && l->state >= LINK_WAIT_MTU)
		{
			int n = 0;
			while(n < active.conn_num && active.conn_handle[n] != l->conn_handle) n++;
			if(n == active.conn_num)
			{
				link_closed(l, 0);
				continue;
			}
		}
		if(l->state == LINK_WAIT_SCAN && link_timed_out(l, CONNECT_TIMEOUT_MS))
			link_closed(l, 0x08);
		else if(l->state == LINK_CONNECTING && link_timed_out(l, CONNECT_TIMEOUT_MS))
			gatt_do_disconnect(l);
		else if(l->state == LINK_CANCELING && link_timed_out(l, CONNECT_TIMEOUT_MS))
			link_closed(l, 0x08);
		else if(l->state == LINK_WAIT_MTU && link_timed_out(l, MTU_WAIT_MS))
		{
			uint16_t mtu = 23;
			if(!rtk_bt_le_gap_get_mtu_size(l->conn_handle, &mtu) && mtu >= 23) l->mtu = mtu;
			link_ready(l);
		}
		else if(l->state == LINK_CONNECTED && l->active && link_timed_out(l, OP_TIMEOUT_MS))
		{
			ESPHome_API_BT_OnError(l->address, l->active->handle, OBK_ATT_ERR_UNLIKELY);
			// Keep the timed-out operation in place until disconnect so a late
			// callback cannot be mistaken for the next ATT request.
			gatt_do_disconnect(l);
		}
	}
	// The vendor's event queue can drop a scan transition under load.
	if((g_bt_proxy.scan_state == BT_PROXY_SCAN_STARTING || g_bt_proxy.scan_state == BT_PROXY_SCAN_STOPPING) &&
		xTaskGetTickCount() - g_bt_proxy.scan_tick >= pdMS_TO_TICKS(MTU_WAIT_MS))
	{
		rtk_bt_le_gap_dev_state_t state;
		if(!rtk_bt_le_gap_get_dev_state(&state))
		{
			if(state.gap_scan_state == RTK_BT_LE_SCAN_STATE_IDLE) g_bt_proxy.scan_state = BT_PROXY_SCAN_IDLE;
			else if(state.gap_scan_state == RTK_BT_LE_SCAN_STATE_SCANNING) g_bt_proxy.scan_state = BT_PROXY_SCAN_ACTIVE;
		}
	}
	scan_update();
}

static void gatt_on_cmd(const gatt_cmd_t* c)
{
	if(c->type == GATT_CMD_TICK)
	{
		gatt_tick();
		return;
	}
	if(c->type == GATT_CMD_STATUS)
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: init %d scan %d packets %d dropped %d",
			g_bt_proxy.init_done, g_bt_proxy.scan_state == BT_PROXY_SCAN_ACTIVE,
			g_bt_proxy.scan_total_packets, g_bt_proxy.scan_dropped_packets);
		for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
		{
			gatt_link_t* l = &g_links[i];
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: link %d state %d handle 0x%04X mtu %u queue %u",
				i, l->state, l->conn_handle, l->mtu, l->q_count);
		}
		return;
	}

	uint64_t address = bd_to_addr(c->bd);
	gatt_link_t* l = link_by_addr(address);
	switch(c->type)
	{
		case GATT_CMD_CONNECT:
			gatt_connect(c, address);
			break;
		case GATT_CMD_DISCONNECT:
			if(l) gatt_do_disconnect(l);
			else ESPHome_API_BT_OnConnection(address, false, 0, 0);
			break;
		case GATT_CMD_DISCONNECT_ALL:
			for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++) gatt_do_disconnect(&g_links[i]);
			break;
		case GATT_CMD_NOTIFY:
			// With REMOTE_CACHING, HA writes the CCCD itself.
			if(l && l->state == LINK_CONNECTED) ESPHome_API_BT_OnNotifyAck(address, c->handle);
			else ESPHome_API_BT_OnError(address, c->handle, OBK_ATT_ERR_UNLIKELY);
			break;
		case GATT_CMD_SERVICES:
		case GATT_CMD_READ:
		case GATT_CMD_WRITE:
		{
			if(l && l->state == LINK_CONNECTED && l->q_count < LINK_QUEUE_LEN)
			{
				gatt_cmd_t* op = pvPortMalloc(sizeof(*op) + c->len);
				if(op)
				{
					memcpy(op, c, sizeof(*op) + c->len);
					l->queue[(l->q_head + l->q_count) % LINK_QUEUE_LEN] = op;
					l->q_count++;
					link_kick(l);
					break;
				}
			}
			ESPHome_API_BT_OnError(address, c->handle, OBK_ATT_ERR_UNLIKELY);
			break;
		}
		default:
			break;
	}
}

static void gatt_on_read(const rtk_bt_gattc_read_ind_t* r)
{
	gatt_link_t* l = link_by_conn(r->conn_handle);
	if(!l || l->state != LINK_CONNECTED || !l->active || l->active->type != GATT_CMD_READ ||
		r->profile_id != OBK_GATTC_PROFILE_ID || r->type != RTK_BT_GATT_CHAR_READ_BY_HANDLE) return;
	uint16_t handle = l->active->handle;
	if(r->status == RTK_BT_STATUS_CONTINUE)
	{
		if(r->by_handle.handle == handle)
		{
			l->read_received = true;
			ESPHome_API_BT_OnRead(l->address, handle, r->by_handle.value, r->by_handle.len);
		}
		return; // SDK sends a separate DONE event after the value
	}
	if(r->status != RTK_BT_STATUS_DONE || !l->read_received)
		ESPHome_API_BT_OnError(l->address, handle, (r->err_code & 0xff) ?: OBK_ATT_ERR_UNLIKELY);
	link_op_done(l);
	link_kick(l);
}

static void gatt_on_write(const rtk_bt_gattc_write_ind_t* r)
{
	gatt_link_t* l = link_by_conn(r->conn_handle);
	if(!l || l->state != LINK_CONNECTED || !l->active || l->active->type != GATT_CMD_WRITE ||
		r->profile_id != OBK_GATTC_PROFILE_ID) return;
	if(r->status != RTK_BT_STATUS_DONE)
		ESPHome_API_BT_OnError(l->address, l->active->handle, (r->err_code & 0xff) ?: OBK_ATT_ERR_UNLIKELY);
	else if(l->active->response) ESPHome_API_BT_OnWrite(l->address, l->active->handle);
	link_op_done(l);
	link_kick(l);
}

static rtk_bt_evt_cb_ret_t hal_bt_gattc_callback(uint8_t evt_code, void* param, uint32_t len)
{
	(void)len;
	if(!bt_lock()) return RTK_BT_EVT_CB_OK;
	if(g_bt_proxy.init_done)
	{
		switch(evt_code)
		{
			case OBK_GATTC_CMD_EVT:
				gatt_on_cmd(param);
				break;
			case RTK_BT_GATTC_EVT_DISCOVER_RESULT_IND:
				disc_on_result(param);
				break;
			case RTK_BT_GATTC_EVT_READ_RESULT_IND:
				gatt_on_read(param);
				break;
			case RTK_BT_GATTC_EVT_WRITE_RESULT_IND:
				gatt_on_write(param);
				break;
			case RTK_BT_GATTC_EVT_MTU_EXCHANGE:
			{
				rtk_bt_gatt_mtu_exchange_ind_t* r = param;
				gatt_link_t* l = link_by_conn(r->conn_handle);
				if(!l) break;
				if(!r->result && r->mtu_size >= 23) l->mtu = r->mtu_size;
				if(l->state == LINK_WAIT_MTU) link_ready(l);
				break;
			}
			case RTK_BT_GATTC_EVT_NOTIFY_IND:
			case RTK_BT_GATTC_EVT_INDICATE_IND:
			{
				rtk_bt_gattc_cccd_value_ind_t* r = param;
				gatt_link_t* l = link_by_conn(r->conn_handle);
				if(l && l->state == LINK_CONNECTED)
					ESPHome_API_BT_OnNotifyData(l->address, r->value_handle, r->value, r->len);
				break;
			}
		}
	}
	bt_unlock();
	return RTK_BT_EVT_CB_OK;
}

static bool gatt_post(gatt_cmd_type_t type, uint64_t address, uint16_t handle,
	uint8_t addr_type, bool response, const uint8_t* data, uint16_t len)
{
	if(!bt_lock()) return false;
	rtk_bt_evt_t* evt = NULL;
	if(g_bt_proxy.init_done)
		evt = rtk_bt_event_create(RTK_BT_LE_GP_GATTC, OBK_GATTC_CMD_EVT, sizeof(gatt_cmd_t) + len);
	bool ok = false;
	if(evt)
	{
		gatt_cmd_t* c = evt->data;
		c->type = type;
		for(int i = 0; i < 6; i++) c->bd[i] = (address >> (8 * i)) & 0xff;
		c->addr_type = addr_type;
		c->response = response;
		c->handle = handle;
		c->len = len;
		if(len) memcpy(c->data, data, len);
		ok = rtk_bt_evt_indicate(evt, NULL) == RTK_BT_OK;
	}
	bt_unlock();
	return ok;
}

bool HAL_BTProxy_GattConnect(uint64_t address, uint8_t address_type)
{
	return address_type <= RTK_BT_LE_ADDR_TYPE_RPA_RANDOM &&
		gatt_post(GATT_CMD_CONNECT, address, 0, address_type, false, NULL, 0);
}

bool HAL_BTProxy_GattDisconnect(uint64_t address)
{
	return gatt_post(GATT_CMD_DISCONNECT, address, 0, 0, false, NULL, 0);
}

bool HAL_BTProxy_GattGetServices(uint64_t address)
{
	return gatt_post(GATT_CMD_SERVICES, address, 0, 0, false, NULL, 0);
}

bool HAL_BTProxy_GattRead(uint64_t address, uint16_t handle)
{
	return gatt_post(GATT_CMD_READ, address, handle, 0, false, NULL, 0);
}

bool HAL_BTProxy_GattWrite(uint64_t address, uint16_t handle, bool response, const uint8_t* data, uint16_t len)
{
	if(len > 512 || (len && !data)) return false;
	return gatt_post(GATT_CMD_WRITE, address, handle, 0, response, data, len);
}

bool HAL_BTProxy_GattNotify(uint64_t address, uint16_t handle, bool enable)
{
	return gatt_post(GATT_CMD_NOTIFY, address, handle, 0, enable, NULL, 0);
}

void HAL_BTProxy_GattDisconnectAll(void)
{
	gatt_post(GATT_CMD_DISCONNECT_ALL, 0, 0, 0, false, NULL, 0);
}

int HAL_BTProxy_GattGetAllocated(uint64_t* allocated, int max, int* limit)
{
	if(limit) *limit = BT_PROXY_GATT_MAX_LINKS;
	int count = 0;
	if(!bt_lock()) return 0;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS && count < max; i++)
	{
		if(g_links[i].state != LINK_FREE)
		{
			if(allocated) allocated[count] = g_links[i].address;
			count++;
		}
	}
	bt_unlock();
	return count;
}

int HAL_BTProxy_GattGetLinkState(void)
{
	int state = 0;
	if(!bt_lock()) return 0;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		int s = l->state == LINK_CONNECTED && g_disc.link != l ? 2 : (l->state != LINK_FREE);
		if(s > state) state = s;
	}
	bt_unlock();
	return state;
}

void HAL_BTProxy_LogStatus(void)
{
	if(!gatt_post(GATT_CMD_STATUS, 0, 0, 0, false, NULL, 0))
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: status unavailable");
}

#endif // ENABLE_BT_PROXY_GATT

// Apply changed scan parameters only when the controller is idle.
static void scan_update(void)
{
	bool wanted = g_bt_proxy.scan_wanted;
#if ENABLE_BT_PROXY_GATT
	if(g_connecting) wanted = false;
#endif
	uint16_t cause = 0;
	if(g_bt_proxy.scan_state == BT_PROXY_SCAN_ACTIVE && (!wanted || g_bt_proxy.scan_changed))
	{
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
		cause = rtk_bt_le_gap_stop_ext_scan();
#else
		cause = rtk_bt_le_gap_stop_scan();
#endif
		if(!cause)
		{
			g_bt_proxy.scan_state = BT_PROXY_SCAN_STOPPING;
			g_bt_proxy.scan_tick = xTaskGetTickCount();
		}
	}
	else if(g_bt_proxy.scan_state == BT_PROXY_SCAN_IDLE)
	{
#if ENABLE_BT_PROXY_GATT
		if(g_connecting && g_connecting->state == LINK_WAIT_SCAN)
		{
			gatt_do_connect(g_connecting);
			return;
		}
#endif
		if(wanted)
		{
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
			cause = rtk_bt_le_gap_set_ext_scan_param(&scan_param);
			if(!cause) cause = rtk_bt_le_gap_start_ext_scan();
#else
			cause = rtk_bt_le_gap_set_scan_param(&scan_param);
			if(!cause) cause = rtk_bt_le_gap_start_scan();
#endif
			if(!cause)
			{
				g_bt_proxy.scan_changed = false;
				g_bt_proxy.scan_applied_active = scan_mode_active();
				g_bt_proxy.scan_state = BT_PROXY_SCAN_STARTING;
				g_bt_proxy.scan_tick = xTaskGetTickCount();
			}
		}
	}
	if(cause) ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: scan update failed, cause %d", cause);
}

static void hal_bt_scan_result(const rtk_bt_le_addr_t* addr, int rssi, const uint8_t* data, int len)
{
	if(!bt_lock()) return;
	if(g_bt_proxy.init_done)
	{
		g_bt_proxy.scan_total_packets++;
		if(!ESPHome_API_PassScanResult(addr->addr_val, rssi, addr->type, data, len))
			g_bt_proxy.scan_dropped_packets++;
	}
	bt_unlock();
}

static rtk_bt_evt_cb_ret_t hal_bt_gap_callback(uint8_t evt_code, void* param, uint32_t len)
{
	(void)len;
#if ENABLE_BT_PROXY_GATT
	// This event is called directly by the SDK stack, outside its event task.
	if(evt_code == RTK_BT_LE_GAP_EVT_REMOTE_CONN_UPDATE_REQ_IND)
	{
		rtk_bt_le_remote_conn_update_req_ind_t* r = param;
		bool ok = r->conn_interval_min >= 6 && r->conn_interval_max <= 3200
			&& r->conn_interval_min <= r->conn_interval_max
			&& r->conn_latency <= 499
			&& r->supv_timeout >= 10 && r->supv_timeout <= 3200;
		return ok ? RTK_BT_EVT_CB_ACCEPT : RTK_BT_EVT_CB_REJECT;
	}
#endif
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	if(evt_code == RTK_BT_LE_GAP_EVT_EXT_SCAN_RES_IND)
	{
		rtk_bt_le_ext_scan_res_ind_t* scan_res_ind = (rtk_bt_le_ext_scan_res_ind_t*)param;
		hal_bt_scan_result(&scan_res_ind->addr, scan_res_ind->rssi, scan_res_ind->data, scan_res_ind->len);
		return RTK_BT_EVT_CB_OK;
	}
#else
	if(evt_code == RTK_BT_LE_GAP_EVT_SCAN_RES_IND)
	{
		rtk_bt_le_scan_res_ind_t* r = param;
		hal_bt_scan_result(&r->adv_report.addr, r->adv_report.rssi, r->adv_report.data, r->adv_report.len);
		return RTK_BT_EVT_CB_OK;
	}
#endif
	if(bt_lock())
	{
		if(g_bt_proxy.init_done)
		{
			switch(evt_code)
			{
				case RTK_BT_LE_GAP_EVT_SCAN_START_IND:
				{
					rtk_bt_le_scan_start_ind_t* r = param;
					if(g_bt_proxy.scan_state != BT_PROXY_SCAN_STARTING) break;
					g_bt_proxy.scan_state = r->err ? BT_PROXY_SCAN_IDLE : BT_PROXY_SCAN_ACTIVE;
					if(!r->err) scan_update();
					break;
				}
				case RTK_BT_LE_GAP_EVT_SCAN_STOP_IND:
				{
					rtk_bt_le_scan_stop_ind_t* r = param;
					if(g_bt_proxy.scan_state != BT_PROXY_SCAN_STOPPING && g_bt_proxy.scan_state != BT_PROXY_SCAN_ACTIVE) break;
					g_bt_proxy.scan_state = r->err ? BT_PROXY_SCAN_ACTIVE : BT_PROXY_SCAN_IDLE;
					if(!r->err) scan_update();
					break;
				}
#if ENABLE_BT_PROXY_GATT
				case RTK_BT_LE_GAP_EVT_CONNECT_IND:
					gatt_on_connect(param);
					break;
				case RTK_BT_LE_GAP_EVT_DISCONN_IND:
				{
					rtk_bt_le_disconn_ind_t* r = param;
					gatt_link_t* l = link_by_conn(r->conn_handle);
					if(l) link_closed(l, l->state == LINK_DISCONNECTING ? 0 : r->reason);
					break;
				}
#endif
			}
		}
		bt_unlock();
	}
	return RTK_BT_EVT_CB_OK;
}

void HAL_BTProxy_StartScan()
{
	if(!bt_lock()) return;
	if(g_bt_proxy.init_done)
	{
		g_bt_proxy.scan_wanted = true;
		scan_update();
	}
	bt_unlock();
}

void HAL_BTProxy_StopScan()
{
	if(!bt_lock()) return;
	if(g_bt_proxy.init_done)
	{
		g_bt_proxy.scan_wanted = false;
		scan_update();
	}
	bt_unlock();
}

void HAL_BTProxy_Init(void)
{
	if(!bt_lock()) return;
	if(g_bt_proxy.init_done || g_bt_proxy.stopping)
	{
		bt_unlock();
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
		bt_unlock();
		return;
	}
	cause = rtk_bt_evt_register_callback(RTK_BT_LE_GP_GAP, hal_bt_gap_callback);
#if ENABLE_BT_PROXY_GATT
	if(!cause) cause = rtk_bt_evt_register_callback(RTK_BT_LE_GP_GATTC, hal_bt_gattc_callback);
	if(!cause) cause = rtk_bt_gattc_register_profile(OBK_GATTC_PROFILE_ID);
#endif
	if(cause)
	{
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: callback/profile init failed, cause %d", cause);
		g_bt_proxy.stopping = true;
		bt_unlock();
		rtk_bt_disable();
		if(bt_lock())
		{
			g_bt_proxy.stopping = false;
			bt_unlock();
		}
		return;
	}
	g_bt_proxy.init_done = true;
	bt_unlock();
}

void HAL_BTProxy_Deinit(void)
{
	if(!bt_lock()) return;
	if(!g_bt_proxy.init_done)
	{
		bt_unlock();
		return;
	}
	g_bt_proxy.init_done = false;
	g_bt_proxy.stopping = true;
	g_bt_proxy.scan_wanted = false;
	g_bt_proxy.scan_state = BT_PROXY_SCAN_IDLE;
#if ENABLE_BT_PROXY_GATT
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		if(l->state == LINK_FREE) continue;
		uint64_t address = l->address;
		link_reset(l);
		ESPHome_API_BT_OnConnection(address, false, 0, 0);
	}
	ESPHome_API_BT_OnConnectionsFreeChanged();
#endif
	bt_unlock();

	// rtk_bt_disable waits for the SDK event task. Let pending callbacks exit.
	rtk_bt_evt_unregister_callback(RTK_BT_LE_GP_GAP);
#if ENABLE_BT_PROXY_GATT
	rtk_bt_evt_unregister_callback(RTK_BT_LE_GP_GATTC);
#endif
	rtk_bt_disable();
	if(bt_lock())
	{
		g_bt_proxy.stopping = false;
		bt_unlock();
	}
}

void HAL_BTProxy_GetMAC(uint8_t* mac)
{
	rtk_bt_le_addr_t bd_addr = { (rtk_bt_le_addr_type_t)0, {0} };
	if(bt_lock())
	{
		if(g_bt_proxy.init_done) rtk_bt_le_gap_get_bd_addr(&bd_addr);
		bt_unlock();
	}
	for(int i = 0; i < 6; i++) mac[i] = bd_addr.addr_val[5 - i];
	uint8_t zero_mac[6] = { 0 };
	uint8_t ff_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	if(memcmp(mac, zero_mac, 6) == 0 || memcmp(mac, ff_mac, 6) == 0)
	{
		WiFI_GetMacAddress((char*)mac);
	}
}

static void scan_set_mode(bool isActive)
{
	if(scan_mode_active() == isActive) return;
#if defined(RTK_BLE_5_0_USE_EXTENDED_ADV) && RTK_BLE_5_0_USE_EXTENDED_ADV
	scan_param.type[0] = isActive ? RTK_BT_LE_SCAN_TYPE_ACTIVE : RTK_BT_LE_SCAN_TYPE_PASSIVE;
	scan_param.type[1] = scan_param.type[0];
#else
	scan_param.type = isActive ? RTK_BT_LE_SCAN_TYPE_ACTIVE : RTK_BT_LE_SCAN_TYPE_PASSIVE;
#endif
	g_bt_proxy.scan_changed = true;
	if(g_bt_proxy.init_done) scan_update();
}

void HAL_BTProxy_SetScanMode(bool isActive)
{
	if(!bt_lock()) return;
	g_bt_proxy.scan_configured_active = isActive;
	scan_set_mode(isActive);
	bt_unlock();
}

void HAL_BTProxy_SetScanModeOverride(bool isActive)
{
	if(!bt_lock()) return;
	if(g_bt_proxy.init_done) scan_set_mode(isActive);
	bt_unlock();
}

bool HAL_BTProxy_GetScanMode(void)
{
	if(!bt_lock()) return false;
	bool active = scan_mode_active();
	bt_unlock();
	return active;
}

bool HAL_BTProxy_GetScannerState(bt_proxy_scanner_state_t* state)
{
	// Called by the API server poll. Skip this sample if the controller is busy.
	if(!g_bt_mutex || xSemaphoreTakeRecursive(g_bt_mutex, 0) != pdTRUE) return false;
	state->state = g_bt_proxy.scan_state;
	state->active = state->state == BT_PROXY_SCAN_IDLE ? scan_mode_active() : g_bt_proxy.scan_applied_active;
	state->configured_active = g_bt_proxy.scan_configured_active;
	bt_unlock();
	return true;
}

void HAL_BTProxy_SetWindowInterval(uint16_t window, uint16_t interval)
{
	if(!bt_lock()) return;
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
	if(g_bt_proxy.init_done) scan_update();
	bt_unlock();
}

void HAL_BTProxy_FilterDuplicates(bool isActive)
{
	if(!bt_lock()) return;
	scan_param.duplicate_opt = isActive ? RTK_BT_LE_SCAN_DUPLICATE_ENABLE : RTK_BT_LE_SCAN_DUPLICATE_DISABLE;
	g_bt_proxy.scan_changed = true;
	if(g_bt_proxy.init_done) scan_update();
	bt_unlock();
}

bool HAL_BTProxy_IsInit(void)
{
	if(!bt_lock()) return false;
	bool initialized = g_bt_proxy.init_done;
	bt_unlock();
	return initialized;
}

void HAL_BTProxy_OnEverySecond(void)
{
#if ENABLE_BT_PROXY_GATT
	gatt_post(GATT_CMD_TICK, 0, 0, 0, false, NULL, 0);
#endif
}

int HAL_BTProxy_GetScanStats(int* init_done, int* scan_active, int* total_packets, int* dropped_packets)
{
	if(!bt_lock()) return 0;
	if(init_done) *init_done = g_bt_proxy.init_done;
	if(scan_active) *scan_active = g_bt_proxy.scan_state == BT_PROXY_SCAN_ACTIVE;
	if(total_packets) *total_packets = g_bt_proxy.scan_total_packets;
	if(dropped_packets) *dropped_packets = g_bt_proxy.scan_dropped_packets;
	bt_unlock();
	return 1;
}

#endif

#endif
