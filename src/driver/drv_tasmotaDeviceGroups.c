

#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
// Commands register, execution API and cmd tokenizer
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "../devicegroups/deviceGroups_public.h"
#include "../devicegroups/deviceGroups_local.h"
#include "../bitmessage/bitmessage_public.h"
#include "lwip/sockets.h"
#include "lwip/ip_addr.h"
#include "lwip/inet.h"
#include "../httpserver/new_http.h"

/* FreeRTOS compatibility: portTICK_PERIOD_MS fallback
   TXW81X and OpenRDA5981 don't define portTICK_PERIOD_MS.
   Other builds already have it defined, so the #ifndef guard protects them.
*/
#ifndef portTICK_PERIOD_MS
  #define portTICK_PERIOD_MS 2
#endif

#define MAX_DGR_QUEUE_SIZE 8
#define MAX_DGR_MEMBERS 32

typedef struct dgrMember_s {
	uint32_t ip;
	uint16_t lastSeq;
	uint16_t acked_sequence;
	uint32_t unicast_count : 30;
	uint32_t reply_pending : 1;
	uint32_t received : 1;
} dgrMember_t;

typedef struct dgrRuntime_s {
	int reliable_power;
	bool status_pending;
	bool discovery_synced;
	uint32_t discovery_power_source;
	uint32_t power_time;
	uint32_t request_time;
	uint32_t reply_time;
	uint32_t next_announcement_time;
	uint32_t initial_discovery_remaining;
	uint32_t next_discovery_time;
	uint16_t discovery_sequence;
	byte reliable_message[MAX_DGR_PACKET];
	uint16_t reliable_message_length;
	uint16_t reliable_sequence;
	uint16_t last_full_status_sequence;
	uint16_t incoming_flags;
	uint32_t no_status_share;
	uint32_t next_ack_check_time;
	uint32_t member_timeout_time;
	uint16_t ack_check_interval;
	bool replies_pending;
	bool awaiting_status;
	int retry_member_cursor;
	dgrMember_t members[MAX_DGR_MEMBERS];
	int member_count;
} dgrRuntime_t;

static dgrRuntime_t *g_dgr_groups[CFG_DEVICE_GROUP_MAX];
static dgrRuntime_t *g_dgr_current;
static int g_dgr_current_index = 0;

// Peers can retain their last received sequence across a local driver restart.
static uint16_t g_dgr_sequences[CFG_DEVICE_GROUP_MAX];
#define g_dgr_send_seq (g_dgr_sequences[g_dgr_current_index])
#define g_dgr_next_announcement_time (g_dgr_current->next_announcement_time)
#define g_dgr_initial_discovery_remaining (g_dgr_current->initial_discovery_remaining)
#define g_dgr_next_discovery_time (g_dgr_current->next_discovery_time)
#define g_dgr_discovery_sequence (g_dgr_current->discovery_sequence)
#define g_dgr_reliable_message (g_dgr_current->reliable_message)
#define g_dgr_reliable_message_length (g_dgr_current->reliable_message_length)
#define g_dgr_reliable_sequence (g_dgr_current->reliable_sequence)
#define g_dgr_last_full_status_sequence (g_dgr_current->last_full_status_sequence)
#define g_dgr_incoming_flags (g_dgr_current->incoming_flags)
#define g_dgr_no_status_share (g_dgr_current->no_status_share)
#define g_dgr_next_ack_check_time (g_dgr_current->next_ack_check_time)
#define g_dgr_member_timeout_time (g_dgr_current->member_timeout_time)
#define g_dgr_ack_check_interval (g_dgr_current->ack_check_interval)
#define g_dgr_retry_member_cursor (g_dgr_current->retry_member_cursor)
#define g_dgrMembers (g_dgr_current->members)
#define g_curDGRMembers (g_dgr_current->member_count)

static void DRV_DGR_ProcessTextCommand(const char *value, byte length) {
	char command[MAX_DGR_PACKET];
	size_t copyLength = length;
	if (copyLength && value[copyLength - 1] == '\0') copyLength--;
	if (copyLength >= sizeof(command)) copyLength = sizeof(command) - 1;
	memcpy(command, value, copyLength);
	command[copyLength] = '\0';
	if (command[0]) CMD_ExecuteCommand(command, COMMAND_FLAG_SOURCE_SCRIPT);
}

static void DRV_DGR_ProcessEvent(const char *value, byte length) {
	char command[MAX_DGR_PACKET];
	size_t valueLength = length;
	if (valueLength && value[valueLength - 1] == '\0') valueLength--;
	if (valueLength > sizeof(command) - 7) valueLength = sizeof(command) - 7;
	memcpy(command, "event ", 6);
	memcpy(command + 6, value, valueLength);
	command[6 + valueLength] = '\0';
	CMD_ExecuteCommand(command, COMMAND_FLAG_SOURCE_SCRIPT);
}

static const char* dgr_group = "239.255.250.250";
static int dgr_port = 4447;
static int dgr_retry_time_left = 5;
static int g_inCmdProcessing = 0;
// lwIP can return descriptor zero, particularly before Wi-Fi is up.
static int g_dgr_socket_receive = -1;
static int g_dgr_socket_send = -1;
// statistics
static int g_dgr_stat_sent = 0;
static int g_dgr_stat_received = 0;
struct sockaddr_in g_mySockAddr;
static struct sockaddr_in addr;

const char *HAL_GetMyIPString();

static uint32_t DGR_TicksToMilliseconds(uint32_t ticks) {
	return ticks * portTICK_PERIOD_MS;
}

void DRV_DGR_Dump(byte *message, int len);
static void DGR_SendFullStatus(const char *groupName, uint32_t target);

static void DGR_ReleaseGroup(int index) {
	if (g_dgr_current == g_dgr_groups[index]) g_dgr_current = NULL;
#if !DGR_USE_TCM
	if (g_dgr_groups[index]) free(g_dgr_groups[index]);
#endif
	g_dgr_groups[index] = NULL;
	DGR_ClearHistory(index);
}

// Activate configured groups, or slot zero for an explicit standalone send.
static bool DGR_SelectGroup(int index) {
	dgrRuntime_t *runtime;
	if (index < 0 || index >= CFG_DEVICE_GROUP_MAX) return false;
	runtime = g_dgr_groups[index];
	if (!runtime) {
#if DGR_USE_TCM
		static dgrRuntime_t slots[CFG_DEVICE_GROUP_MAX];
		runtime = &slots[index];
#else
		runtime = malloc(sizeof(*runtime));
		if (!runtime) return false;
#endif
		memset(runtime, 0, sizeof(*runtime));
		if (!g_dgr_sequences[index]) g_dgr_sequences[index] = 1;
		runtime->last_full_status_sequence = 0xFFFF;
		runtime->ack_check_interval = DGR_ACK_INITIAL_INTERVAL;
		g_dgr_groups[index] = runtime;
	}
	g_dgr_current_index = index;
	g_dgr_current = runtime;
	return true;
}

static int DGR_SelectGroupByName(const char *groupName) {
	int i;
	if (groupName) {
		for (i = 0; i < CFG_DEVICE_GROUP_MAX; i++) {
			const char *configuredName = CFG_DeviceGroups_GetNameByIndex(i);
			if (configuredName[0] && strcmp(configuredName, groupName) == 0) {
				return DGR_SelectGroup(i) ? i : -2;
			}
		}
	}
	return -1;
}

//
// A DGR outgoing packets queue mechanism.
// Used to send all DGR on quick tick 
// (instead of doing it in-place, from MQTT callback etc)
typedef struct dgrPacket_s {
	struct dgrPacket_s *next;
	byte buffer[MAX_DGR_PACKET];
	uint16_t length;
	byte group_index;
	uint32_t target_ip;  // 0 = multicast, non-zero = unicast to this IP
} dgrPacket_t;

// the list is not allocated before first use
dgrPacket_t *dgr_pending = 0;
dgrPacket_t *dgr_pending_tail = 0;
int dgr_total_alloced_queue_size = 0;

static SemaphoreHandle_t g_mutex = 0;
static SemaphoreHandle_t g_stateMutex;
static bool g_dgrActive;
static bool g_stopPending;
static bool g_busy;

// State lock precedes the queue lock. A command callback may request stop
// from inside DGR_Parse, so defer freeing its group until the callback returns.
static void DGR_ClearState(void) {
	int i;
	for (i = 0; i < CFG_DEVICE_GROUP_MAX; i++) DGR_ReleaseGroup(i);
	while (dgr_pending) {
		dgrPacket_t *packet = dgr_pending;
		dgr_pending = packet->next;
		free(packet);
	}
	dgr_pending_tail = NULL;
	dgr_total_alloced_queue_size = 0;
	g_stopPending = false;
}

static void DGR_FinishState(void) {
	while (!xSemaphoreTake(g_mutex, 10)) {
		// Queue operations are bounded and never wait for the state lock.
	}
	g_busy = false;
	if (g_stopPending) DGR_ClearState();
	xSemaphoreGive(g_stateMutex);
	xSemaphoreGive(g_mutex);
}

static bool DGR_BeginState(void) {
	if (!g_stateMutex || !xSemaphoreTake(g_stateMutex, 10)) return false;
	if (xSemaphoreTake(g_mutex, 10)) {
		if (g_dgrActive && !g_busy) {
			g_busy = true;
			xSemaphoreGive(g_mutex);
			return true;
		}
		xSemaphoreGive(g_mutex);
	}
	xSemaphoreGive(g_stateMutex);
	return false;
}

#if WINDOWS
int DGR_AllocatedGroupsForTest(void) {
	int i, count = 0;
	for (i = 0; i < CFG_DEVICE_GROUP_MAX; i++) if (g_dgr_groups[i]) count++;
	return count;
}
#endif

// Adds a packet to DGR send queue. Can be called from anywhere, MQTT callback, etc.
// We don't send UDP DGR packets directly from MQTT callback, because it would crash device in some cases....
static bool DGR_AddToSendQueueInternal(byte *data, int len, uint32_t target_ip) {
	dgrPacket_t *p;
	bool taken;
	if(data == 0 || len <= 0 || len > MAX_DGR_PACKET) {
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DGR_AddToSendQueue: invalid DGR packet length - %i", len);
		return false;
	}	
	if (!g_mutex) return false;
	taken = xSemaphoreTake(g_mutex, 10);
	if (taken == false) {
		return false;
	}
	p = dgr_pending;
	while(p) {
		if(p->length == 0) {
			// this packet can be reused
			break;
		}
		p = p->next;
	}
	if(p == 0) {
		if (dgr_total_alloced_queue_size >= MAX_DGR_QUEUE_SIZE) {
			addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DGR_AddToSendQueue: DGR queue grew to big, will drop packet");
			xSemaphoreGive(g_mutex);
			return false;
		}
		p = malloc(sizeof(dgrPacket_t));
		if (p == 0) {
			xSemaphoreGive(g_mutex);
			return false;
		}
		dgr_total_alloced_queue_size++;
		p->next = 0;
		if (dgr_pending_tail) {
			dgr_pending_tail->next = p;
		} else {
			dgr_pending = p;
		}
		dgr_pending_tail = p;
	}
	p->length = len;
	p->group_index = g_dgr_current_index;
	p->target_ip = target_ip;
	memcpy(p->buffer,data,len);
	xSemaphoreGive(g_mutex);
	return true;
}
void DGR_AddToSendQueue(byte *data, int len) {
	DGR_AddToSendQueueInternal(data, len, 0);
}
void DGR_AddToUnicastSendQueue(byte *data, int len, uint32_t target_ip) {
	DGR_AddToSendQueueInternal(data, len, target_ip);
}

static void DGR_RecordReliableMessage(byte *data, int len, uint16_t sequence, int relayPower) {
	uint32_t now;
	if (len <= 0 || len > MAX_DGR_PACKET) {
		return;
	}
	memcpy(g_dgr_reliable_message, data, len);
	g_dgr_reliable_message_length = len;
	g_dgr_reliable_sequence = sequence;
	g_dgr_current->reliable_power = relayPower;
	g_dgr_ack_check_interval = DGR_ACK_INITIAL_INTERVAL;
	now = DGR_TicksToMilliseconds(xTaskGetTickCount());
	g_dgr_next_ack_check_time = now + g_dgr_ack_check_interval;
	g_dgr_member_timeout_time = now + DGR_MEMBER_TIMEOUT;
	g_dgr_next_announcement_time = now + DGR_ANNOUNCEMENT_INTERVAL;
	g_dgr_retry_member_cursor = 0;
}

void DGR_FlushSendQueue() {
	dgrPacket_t *p;
	int nbytes;
	bool taken;

	if (!g_mutex) return;
	taken = xSemaphoreTake(g_mutex, 1);
	if (taken == false) {
		return;
	}
	p = dgr_pending;
	while(p) {
		if(p->length != 0) {
			struct sockaddr_in dest_addr;
			memset(&dest_addr, 0, sizeof(dest_addr));
			dest_addr.sin_family = AF_INET;
			dest_addr.sin_port = htons(dgr_port);
			if (p->target_ip != 0) {
				dest_addr.sin_addr.s_addr = p->target_ip;
			} else {
				dest_addr.sin_addr.s_addr = inet_addr(dgr_group);
			}
			g_dgr_stat_sent++;
			nbytes = sendto(
				g_dgr_socket_send,
			   (const char*) p->buffer,
				p->length,
				0,
				(struct sockaddr*) &dest_addr,
				sizeof(dest_addr)
			);
#if 0
			rtos_delay_milliseconds(1);
			nbytes = sendto(
				g_dgr_socket_send,
			   (const char*) p->buffer,
				p->length,
				0,
				(struct sockaddr*) &addr,
				sizeof(addr)
			);
#endif
			p->length = 0;
		}
		p = p->next;
	}
	xSemaphoreGive(g_mutex);

}

#if WINDOWS
int DGR_GetPendingPacketCountForTest(void) {
	dgrPacket_t *p;
	int count = 0;
	bool taken;
	if (g_mutex == 0) {
		return 0;
	}
	taken = xSemaphoreTake(g_mutex, 10);
	if (taken == false) {
		return -1;
	}
	for (p = dgr_pending; p; p = p->next) {
		if (p->length != 0) {
			count++;
		}
	}
	xSemaphoreGive(g_mutex);
	return count;
}

int DGR_GetPendingPacketByteForTest(int packetIndex, int byteIndex) {
	dgrPacket_t *p;
	int pendingIndex = 0;
	int result = -1;
	bool taken;
	if (packetIndex < 0 || byteIndex < 0 || g_mutex == 0) {
		return -1;
	}
	taken = xSemaphoreTake(g_mutex, 10);
	if (taken == false) {
		return -1;
	}
	for (p = dgr_pending; p; p = p->next) {
		if (p->length == 0) continue;
		if (pendingIndex == packetIndex) {
			if (byteIndex < p->length) result = p->buffer[byteIndex];
			break;
		}
		pendingIndex++;
	}
	xSemaphoreGive(g_mutex);
	return result;
}

#endif
byte Val255ToVal100(byte v){ 
	float fr;
	// convert to our 0-100 range
	fr = v / 255.0f;
	v = fr * 100;
	return v;
}
byte Val100ToVal255(byte v) {
	// The receiver truncates when converting back to percent.
	return (v * 255 + 99) / 100;
}
void DRV_DGR_CreateSocket_Send() {
    // create what looks like an ordinary UDP socket
    g_dgr_socket_send = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_dgr_socket_send < 0) {
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Send: failed to do socket");
        return;
    }
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Send: socket created");
}
static bool DGR_HasLight(void) {
#if ENABLE_LED_BASIC
	return PIN_CountPinsWithRoleOrRole(IOR_PWM, IOR_PWM_n) > 0 || LED_IsLedDriverChipRunning();
#else
	return false;
#endif
}

static bool DGR_IsRelayGroup(void) {
	return CFG_DeviceGroups_GetTie(g_dgr_current_index) || !DGR_HasLight();
}

static void DGR_ExpectStatus(uint32_t now) {
	g_dgr_current->request_time = now;
	g_dgr_current->awaiting_status = true;
}

static bool DGR_BeginSend(const char *groupName, bool automatic) {
	int index;
	if (g_inCmdProcessing || !DGR_BeginState()) return false;
	index = DGR_SelectGroupByName(groupName);
	if (index >= 0) {
		if (!automatic || !g_dgr_initial_discovery_remaining) return true;
		// After the first RESET a local switch wins even if no reply has
		// arrived yet. Keep startup changes quiet before the first probe.
		if ((g_dgr_current->discovery_synced || g_dgr_initial_discovery_remaining < 10)
			&& DGR_IsRelayGroup()) {
			g_dgr_initial_discovery_remaining = 0;
			// Native replies to our probes may still be in flight.
			DGR_ExpectStatus(DGR_TicksToMilliseconds(xTaskGetTickCount()));
			return true;
		}
	} else if (!automatic && index == -1 && DGR_SelectGroup(0)) {
		return true;
	}
	DGR_FinishState();
	return false;
}

static void DGR_FinishSend(byte *message, int len, const char *groupName, bool automatic, int relayPower) {
	// Only automatic updates describe local state. Explicit DGR_Send* values
	// can differ from it and must never be replaced by a local status packet.
	// For relay-only groups a power update already contains the whole state.
	if (automatic && g_dgr_reliable_message_length && !DGR_IsRelayGroup()) {
		DGR_SendFullStatus(groupName, 0);
	} else if (DGR_AddToSendQueueInternal(message, len, 0)) {
		if (automatic) DGR_RecordReliableMessage(message, len, g_dgr_send_seq, relayPower);
		if (++g_dgr_send_seq == 0) g_dgr_send_seq = 1;
	} else if (automatic) {
		g_dgr_current->status_pending = true;
	}
	DGR_FinishState();
}

void DRV_DGR_Dump(byte *message, int len){
	char tmp[100];
	char *p = tmp;
	for (int i = 0; i < len && i < 49; i++){
		sprintf(p, "%02X", message[i]);
		p+=2;
	}
	*p = 0;
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_Send_Generic: %s",tmp);
}

// A local change has no peer address. The broadcast address cannot
// identify a sender of a status reply.
#define DGR_LOCAL_POWER 0xFFFFFFFFu

static void DGR_RecordPowerSource(uint32_t source) {
	g_dgr_current->discovery_power_source = source;
	g_dgr_current->power_time = DGR_TicksToMilliseconds(xTaskGetTickCount());
}

static void DRV_DGR_Send_Power(const char *groupName, int channelValues, int numChannels, bool automatic) {
	int len;
	byte message[64];
	if (!DGR_BeginSend(groupName, automatic)) return;
	if (automatic && DGR_IsRelayGroup()) DGR_RecordPowerSource(DGR_LOCAL_POWER);
	len = DGR_Quick_FormatPowerState(message,sizeof(message),groupName,g_dgr_send_seq, 0,channelValues, numChannels);
	DGR_FinishSend(message, len, groupName, automatic, DGR_IsRelayGroup() ? channelValues : -1);
}

static void DRV_DGR_Send_Brightness(const char *groupName, byte brightness, bool automatic) {
	int len;
	byte message[64];
	if (!DGR_BeginSend(groupName, automatic)) return;
	len = DGR_Quick_FormatBrightness(message,sizeof(message),groupName,g_dgr_send_seq, 0, brightness);
	DGR_FinishSend(message, len, groupName, automatic, -1);
}

static void DRV_DGR_Send_RGBCW(const char *groupName, byte *rgbcw, bool automatic) {
	int len;
	byte message[64];
	if (!DGR_BeginSend(groupName, automatic)) return;
	len = DGR_Quick_FormatRGBCW(message,sizeof(message),groupName,g_dgr_send_seq, 0, rgbcw[0],rgbcw[1],rgbcw[2],rgbcw[3],rgbcw[4]);
	DGR_FinishSend(message, len, groupName, automatic, -1);
}

static void DRV_DGR_Send_FixedColor(const char *groupName, int colorIndex) {
	int len;
	byte message[64];
	if (!DGR_BeginSend(groupName, false)) return;
	len = DGR_Quick_FormatFixedColor(message, sizeof(message), groupName, g_dgr_send_seq, 0, colorIndex);
	DGR_FinishSend(message, len, groupName, false, -1);
}

// Send announcement message (heartbeat)
void DRV_DGR_SendAnnouncement(const char *groupName) {
	int len;
	byte message[64];

	// Announcements are always sent, even during command processing
	if (DGR_SelectGroupByName(groupName) < 0) return;
	len = DGR_Quick_FormatAnnouncement(message, sizeof(message), groupName, g_dgr_send_seq);

	// Don't increment sequence for announcements (they use current sequence)
	// But we still queue them
	DGR_AddToSendQueue(message, len);
}

void DRV_DGR_CreateSocket_Receive() {

    struct sockaddr_in addr;
    struct ip_mreq mreq;
    int flag = 1;
	int broadcast = 0;
	int iResult = 1;

    // create what looks like an ordinary UDP socket
    g_dgr_socket_receive = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (g_dgr_socket_receive < 0) {
		g_dgr_socket_receive = -1;
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Receive: failed to do socket");
        return ;
    }

	if(broadcast)
	{
		iResult = setsockopt(g_dgr_socket_receive, SOL_SOCKET, SO_BROADCAST, (char *)&flag, sizeof(flag));
		if (iResult != 0)
		{
			addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Receive: failed to do setsockopt SO_BROADCAST");
			close(g_dgr_socket_receive);
			g_dgr_socket_receive = -1;
			return ;
		}
	}
	else{
		// allow multiple sockets to use the same PORT number
		if (
			setsockopt(
				g_dgr_socket_receive, SOL_SOCKET, SO_REUSEADDR, (char*) &flag, sizeof(flag)
			) < 0
		){
			addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Receive: failed to do setsockopt SO_REUSEADDR");
			close(g_dgr_socket_receive);
			g_dgr_socket_receive = -1;
		  return ;
		}
	}

    // set up destination address
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY); // differs from sender
    addr.sin_port = htons(dgr_port);

    // bind to receive address
    if (bind(g_dgr_socket_receive, (struct sockaddr*) &addr, sizeof(addr)) < 0) {
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Receive: failed to do bind");
		close(g_dgr_socket_receive);
		g_dgr_socket_receive = -1;
        return ;
    }

    //if(0 != setsockopt(g_dgr_socket_receive,SOL_SOCKET,SO_BROADCAST,(const char*)&flag,sizeof(int))) {
    //    return 1;
    //}

	if(broadcast)
	{

	}
	else
	{
	    // use setsockopt() to request that the kernel join a multicast group
		mreq.imr_multiaddr.s_addr = inet_addr(dgr_group);
		//mreq.imr_interface.s_addr = htonl(INADDR_ANY);
		mreq.imr_interface.s_addr = htonl(INADDR_ANY);//inet_addr(MY_CAPTURE_IP);
    	///mreq.imr_interface.s_addr = inet_addr("192.168.0.122");
		iResult = setsockopt(g_dgr_socket_receive, IPPROTO_IP, IP_ADD_MEMBERSHIP, (char*) &mreq, sizeof(mreq));
		if (iResult < 0) {
			addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Receive: failed to do setsockopt IP_ADD_MEMBERSHIP %i",iResult);
			close(g_dgr_socket_receive);
			g_dgr_socket_receive = -1;
			return ;
		}
	}

	lwip_fcntl(g_dgr_socket_receive, F_SETFL,O_NONBLOCK);

	addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_CreateSocket_Receive: Socket created, waiting for packets");
}

#if ENABLE_LED_BASIC
void DRV_DGR_processRGBCW(byte *rgbcw) {
	addLogAdv(LOG_DEBUG, LOG_FEATURE_DGR, "DRV_DGR_setFinalRGBCW: %i,%i,%i,%i,%i", (int)rgbcw[0], (int)rgbcw[1], (int)rgbcw[2], (int)rgbcw[3], (int)rgbcw[4]);

	LED_SetFinalRGBCW(rgbcw);
}
#endif
static bool DGR_HasOutput(int ch) {
	return CHANNEL_HasChannelPinWithRoleOrRole(ch, IOR_Relay, IOR_Relay_n)
		|| CHANNEL_HasChannelPinWithRoleOrRole(ch, IOR_LED, IOR_LED_n);
}

static bool DGR_IsPowerChannel(int ch) {
	return DGR_HasOutput(ch)
		|| CHANNEL_HasChannelPinWithRoleOrRole(ch, IOR_Button, IOR_Button_n)
		|| CHANNEL_HasChannelPinWithRoleOrRole(ch, IOR_Button_pd, IOR_Button_pd_n);
}

static int DGR_FirstRelayChannel(void) {
	int ch;
	if (DGR_HasOutput(0)) return 0;
	if (!DGR_IsPowerChannel(0)) return 1;
	// A button on zero starts a button-only remote, but cannot shift a relay.
	for (ch = 1; ch < CHANNEL_MAX; ch++) {
		if (DGR_HasOutput(ch)) return 1;
	}
	return 0;
}

static int DGR_GetRelayState(int *count) {
	int start = DGR_FirstRelayChannel();
	int states = 0;
	int i;
	*count = 0;
	for (i = 0; i < CHANNEL_MAX - start && i < 24; i++) {
		if (!DGR_IsPowerChannel(start + i)) continue;
		*count = i + 1;
		if (CHANNEL_Get(start + i)) states |= 1 << i;
	}
	return states;
}

void DRV_DGR_processPower(int relayStates, byte relaysCount) {
	int startIndex;
	int i;
	int ch;

	addLogAdv(LOG_DEBUG, LOG_FEATURE_DGR, "DRV_DGR_processPower: cnt %i, val %i", (int)relaysCount, relayStates);

	if (g_dgr_current && relaysCount && !(g_dgr_incoming_flags & DGR_FLAG_FULL_STATUS)
		&& DGR_IsRelayGroup()) DGR_RecordPowerSource(addr.sin_addr.s_addr);
	if (g_dgr_current && g_dgr_initial_discovery_remaining && relaysCount) {
		g_dgr_current->discovery_synced = true;
	}
	if (CFG_DeviceGroups_GetTie(g_dgr_current_index) > 0) {
		int relay = CFG_DeviceGroups_GetTie(g_dgr_current_index);
		startIndex = DGR_FirstRelayChannel();
		ch = startIndex + relay - 1;
		CHANNEL_Set(ch, BIT_CHECK(relayStates, 0), 0);
		return;
	}

#if ENABLE_LED_BASIC
	if (DGR_HasLight()) {
		LED_SetEnableAll(BIT_CHECK(relayStates,0));
	} else 
#endif
	{
		startIndex = DGR_FirstRelayChannel();
		for(i = 0; i < relaysCount; i++) {
			int bOn;
			bOn = BIT_CHECK(relayStates,i);
			ch = startIndex+i;
			if(bOn) {
				if(CHANNEL_HasChannelPinWithRoleOrRole(ch,IOR_PWM,IOR_PWM_n)) {

				} else {
					CHANNEL_Set(ch,1,0);
				}
			} else {
				CHANNEL_Set(ch,0,0);
			}
		}
	}
}
#if ENABLE_LED_BASIC
void DRV_DGR_processBrightnessPowerOn(byte brightness) {
	addLogAdv(LOG_DEBUG, LOG_FEATURE_DGR,"DRV_DGR_processBrightnessPowerOn: %i",(int)brightness);

	LED_SetDimmer(Val255ToVal100(brightness));
}
void DRV_DGR_processLightFixedColor(byte fixedColor) {
	addLogAdv(LOG_DEBUG, LOG_FEATURE_DGR, "DRV_DGR_processLightFixedColor: %i", (int)fixedColor);

	LED_SetColorByIndex(fixedColor);
}
void DRV_DGR_processLightBrightness(byte brightness) {
	addLogAdv(LOG_DEBUG, LOG_FEATURE_DGR,"DRV_DGR_processLightBrightness: %i",(int)brightness);

	LED_SetDimmer(Val255ToVal100(brightness));
}
#endif


#if WINDOWS
int DGR_GetMemberCountForTest(void) {
	return g_dgr_current ? g_curDGRMembers : 0;
}
#endif

dgrMember_t *findMember() {
	int i, ip;

	ip = addr.sin_addr.s_addr;;

	for(i = 0; i < g_curDGRMembers; i++) {
		if(g_dgrMembers[i].ip == ip) {
			return &g_dgrMembers[i];
		}
	}
	i = g_curDGRMembers;
	if(i>=MAX_DGR_MEMBERS)
		return 0;
	g_curDGRMembers ++;
	g_dgrMembers[i].ip = ip;
	g_dgrMembers[i].lastSeq = 0;
	g_dgrMembers[i].received = false;
	g_dgrMembers[i].acked_sequence = 0;
	g_dgrMembers[i].unicast_count = 0;
	g_dgrMembers[i].reply_pending = false;
	return &g_dgrMembers[i];
}

static bool DGR_IsSequenceNewer(uint16_t sequence, uint16_t previous) {
	return (int16_t)(sequence - previous) > 0;
}

int DGR_CheckSequence(uint16_t seq) {
	dgrMember_t *m;

	m = findMember();
	
	if (m == 0) {
		addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_DGR, "DGR_CheckSequence: no member found");
		return 1;
	}
	addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_DGR, "DGR_CheckSequence: argument %i, last %i",(int)seq, (int)m->lastSeq);
	
	// A solicited snapshot can overtake the sender's live update. Learn
	// once, without advancing the live receive sequence. Still ACK repeats.
	if (g_dgr_incoming_flags == (DGR_FLAG_FULL_STATUS | DGR_FLAG_DIRECT) && DGR_IsRelayGroup()) {
		return g_dgr_current->discovery_synced;
	}
	if (m->received && !DGR_IsSequenceNewer(seq, m->lastSeq)) {
		addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_DGR, "Seq failed");
		return 1;
	}
	m->received = true;
	m->lastSeq = seq;
	addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_DGR, "Seq ok");
	return 0;
}

void DGR_HandleIncomingACK(uint16_t seq) {
	dgrMember_t *m = findMember();
	if (m == 0) {
		return;
	}
	/* Sequence zero is not transmitted and therefore serves as the initial
	 * sentinel.  The signed delta handles normal uint16_t wrap-around without
	 * allowing a delayed ACK to move the member backwards. */
	if (!m->acked_sequence || DGR_IsSequenceNewer(seq, m->acked_sequence)) {
		m->acked_sequence = seq;
	}
}

static bool DGR_TimeReached(uint32_t now, uint32_t deadline) {
	return (int32_t)(now - deadline) >= 0;
}

static void DGR_StartDiscovery(void) {
	uint32_t now = DGR_TicksToMilliseconds(xTaskGetTickCount());
	g_dgr_current->discovery_synced = false;
	g_dgr_current->discovery_power_source = 0;
	g_dgr_current->awaiting_status = false;
	g_dgr_initial_discovery_remaining = 10;
	g_dgr_discovery_sequence = g_dgr_send_seq++;
	if (g_dgr_send_seq == 0) {
		g_dgr_send_seq = 1;
	}
	g_dgr_next_discovery_time = now + DGR_DISCOVERY_START_DELAY;
	g_dgr_next_announcement_time = 0xFFFFFFFF;
	g_dgr_reliable_message_length = 0;
	g_dgr_next_ack_check_time = 0;
}

#if WINDOWS
int DGR_IsTimeReachedForTest(uint32_t now, uint32_t deadline) {
	return DGR_TimeReached(now, deadline);
}
int DGR_IsSequenceNewerForTest(uint16_t sequence, uint16_t previous) {
	return DGR_IsSequenceNewer(sequence, previous);
}
uint32_t DGR_TicksToMillisecondsForTest(uint32_t ticks) {
	return DGR_TicksToMilliseconds(ticks);
}
#endif

static void DRV_DGR_RunEverySecondLocked() {
	const char *myip;
	uint32_t now;
	const char *groupName;
	int groupIndex;

	// TODO: do it only on IP change?
	myip = HAL_GetMyIPString();
	g_mySockAddr.sin_addr.s_addr = inet_addr(myip);

	if(g_dgr_socket_receive < 0 || g_dgr_socket_send < 0) {
		dgr_retry_time_left--;
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"no sockets, will retry creation soon, in %i secs",dgr_retry_time_left);

		if(dgr_retry_time_left <= 0){
			dgr_retry_time_left = 5;
				if(g_dgr_socket_receive < 0){
					DRV_DGR_CreateSocket_Receive();
				}
				if(g_dgr_socket_send < 0){
					DRV_DGR_CreateSocket_Send();
				}
				if (g_dgr_socket_receive >= 0 && g_dgr_socket_send >= 0) {
					for (groupIndex = 0; groupIndex < CFG_DEVICE_GROUP_MAX; groupIndex++) {
						groupName = CFG_DeviceGroups_GetNameByIndex(groupIndex);
						if (groupName[0]) {
							if (!DGR_SelectGroup(groupIndex)) continue;
							DGR_StartDiscovery();
						}
					}
				}
		}
		return;
	}

	now = DGR_TicksToMilliseconds(xTaskGetTickCount());  // Current time in milliseconds
	for (groupIndex = 0; groupIndex < CFG_DEVICE_GROUP_MAX; groupIndex++) {
		groupName = CFG_DeviceGroups_GetNameByIndex(groupIndex);
		if (!groupName[0]) continue;
		if (!DGR_SelectGroup(groupIndex)) continue;
		if (!g_dgr_initial_discovery_remaining && DGR_TimeReached(now, g_dgr_next_announcement_time)) {
			DRV_DGR_SendAnnouncement(groupName);
			g_dgr_next_announcement_time = now + DGR_ANNOUNCEMENT_INTERVAL + (rand() % 10000);
		}
	}
}

void DRV_DGR_RunEverySecond() {
	if (!DGR_BeginState()) return;
	DRV_DGR_RunEverySecondLocked();
	DGR_FinishState();
}
void DGR_SpoofNextDGRPacketSource(const char *ipStrs) {
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = inet_addr(ipStrs);
	addr.sin_port = htons(dgr_port);
}

static void DGR_SendFullStatus(const char *groupName, uint32_t target) {
	byte message[128];
	byte rgbcw[5] = { 0 };
	int len;
	int relayStates = 0;
	int numChannels = 0;
	int startIndex;
	int shareFlags = CFG_DeviceGroups_GetSendFlags();
	byte brightness = 0;
	byte scheme = 0;
	int i;
	int tie;
	if (DGR_SelectGroupByName(groupName) < 0) return;
	if (g_dgr_initial_discovery_remaining) {
		return;
	}
	tie = CFG_DeviceGroups_GetTie(g_dgr_current_index);

#if ENABLE_LED_BASIC
	if (DGR_HasLight()) {
		relayStates = LED_GetEnableAll() ? 1 : 0;
		numChannels = 1;
		brightness = Val100ToVal255(LED_GetDimmer());
		scheme = LED_GetMode();
		// Brightness is a separate item. Send the unscaled colour even when off.
		for (i = 0; i < 5; i++) {
			if (scheme == Light_Anim || (scheme == Light_Temperature && i < 3)
				|| (i >= 3 && (scheme == Light_RGB || CFG_HasFlag(OBK_FLAG_LED_FORCE_MODE_RGB)))) continue;
			rgbcw[i] = led_baseColors[i];
		}
	} else
#endif
	{
		relayStates = DGR_GetRelayState(&numChannels);
		shareFlags &= DGR_SHARE_POWER;
	}
	if (tie > 0) {
		shareFlags &= DGR_SHARE_POWER;
		startIndex = DGR_FirstRelayChannel();
		relayStates = CHANNEL_Get(startIndex + tie - 1) ? 1 : 0;
		numChannels = 1;
	}

	len = DGR_Quick_FormatFullStatus(message, sizeof(message), groupName, g_dgr_send_seq,
		target && DGR_IsRelayGroup(), relayStates, numChannels, shareFlags, g_dgr_no_status_share, brightness, scheme, rgbcw);
	// Discovery probes repeat. Never replace the group retry or schedule a
	// multicast fallback when a reply to one joining peer cannot be queued.
	if (!DGR_AddToSendQueueInternal(message, len, target)) {
		if (!target) g_dgr_current->status_pending = true;
		return;
	}
	if (!target) {
		g_dgr_current->status_pending = false;
		DGR_RecordReliableMessage(message, len, g_dgr_send_seq,
			DGR_IsRelayGroup() && (shareFlags & ~g_dgr_no_status_share & DGR_SHARE_POWER) ? relayStates : -1);
	}
	g_dgr_last_full_status_sequence = g_dgr_send_seq;
	if (++g_dgr_send_seq == 0) g_dgr_send_seq = 1;
}

static void DRV_DGR_SendFullStatus_Callback(void) {
	dgrMember_t *member = findMember();
	uint32_t now;
	if (!member || !member->ip || g_dgr_initial_discovery_remaining) return;
	now = DGR_TicksToMilliseconds(xTaskGetTickCount());
	DGR_ExpectStatus(now);
	if (!(g_dgr_incoming_flags & DGR_FLAG_RESET)
		&& member->acked_sequence == g_dgr_last_full_status_sequence) return;
	if (!DGR_IsRelayGroup()) {
		DGR_SendFullStatus(CFG_DeviceGroups_GetNameByIndex(g_dgr_current_index), member->ip);
		return;
	}
	// Allow a probe interval and one live retry so a switch alongside
	// the request can arrive first. A staggered join extends the batch,
	// but another probe from a waiting member must not postpone it.
	if (!member->reply_pending) {
		member->reply_pending = true;
		g_dgr_current->replies_pending = true;
		g_dgr_current->reply_time = now + DGR_RELAY_REPLY_DELAY;
	}
}

// A peer that ACKed a later explicit send will ignore the older retry.
static bool DGR_MemberCaughtUp(const dgrMember_t *member) {
	uint16_t ack = member->acked_sequence;
	return ack && (ack == g_dgr_reliable_sequence || DGR_IsSequenceNewer(ack, g_dgr_reliable_sequence));
}

static void DGR_RunReplies(uint32_t now) {
	int i;
	if (now - g_dgr_current->request_time >= 2 * DGR_DISCOVERY_INTERVAL)
		g_dgr_current->awaiting_status = false;
	if (!g_dgr_current->replies_pending || !DGR_TimeReached(now, g_dgr_current->reply_time)) return;
	g_dgr_current->replies_pending = false;
	for (i = 0; i < g_curDGRMembers; i++) {
		dgrMember_t *member = &g_dgrMembers[i];
		if (!member->reply_pending) continue;
		member->reply_pending = false;
		// Let the live retry reach this member first. An ACK for a later
		// snapshot would otherwise retire the retry even if the switch was lost.
		if (g_dgr_reliable_message_length && !DGR_MemberCaughtUp(member)
			&& g_dgr_current->discovery_power_source == DGR_LOCAL_POWER) continue;
		DGR_SendFullStatus(CFG_DeviceGroups_GetNameByIndex(g_dgr_current_index), member->ip);
	}
}

static void DGR_RunDiscovery(uint32_t now) {
	byte message[64];
	const char *groupName;
	int flags;
	int len;

	if (!g_dgr_initial_discovery_remaining || !DGR_TimeReached(now, g_dgr_next_discovery_time)) {
		return;
	}
	groupName = CFG_DeviceGroups_GetNameByIndex(g_dgr_current_index);
	// Space probes at the Tasmota discovery cadence.
	g_dgr_next_discovery_time = now + DGR_DISCOVERY_INTERVAL;
	if (g_dgr_initial_discovery_remaining == 1) {
		g_dgr_initial_discovery_remaining = 0;
		// Echoing a learned snapshot can undo a switch made as we finish joining.
		if (g_dgr_current->discovery_synced && DGR_IsRelayGroup()) {
			g_dgr_next_announcement_time = now;
			return;
		}
		DGR_SendFullStatus(groupName, 0);
		return;
	}
	flags = DGR_FLAG_STATUS_REQUEST;
	// Repeat RESET on the first three probes so a lost first multicast
	// does not leave peers rejecting this boot's low sequence numbers.
	if (g_dgr_initial_discovery_remaining >= 8) {
		flags |= DGR_FLAG_RESET;
	}
	len = DGR_Quick_FormatStatusRequestWithFlags(message, sizeof(message), groupName,
		g_dgr_discovery_sequence, flags);
	if (DGR_AddToSendQueueInternal(message, len, 0)) {
		g_dgr_initial_discovery_remaining--;
		// If only the last probe reached a relay, allow its deferred reply
		// and a receive tick before publishing our own state.
		if (g_dgr_initial_discovery_remaining == 1 && !g_dgr_current->discovery_synced && DGR_IsRelayGroup())
			g_dgr_next_discovery_time += DGR_RELAY_REPLY_DELAY;
	}
}

static void DGR_RunReliability(uint32_t now) {
	bool sent = false;
	int memberCount;
	int startCursor;
	int visited;
	int i;

	if (!g_dgr_reliable_message_length || !DGR_TimeReached(now, g_dgr_next_ack_check_time)) {
		return;
	}
	// Another peer may have switched the relay while this update awaited ACKs.
	// Explicit commands and light updates (-1) need not match the relay state.
	if (g_dgr_current->reliable_power >= 0) {
		int tie = CFG_DeviceGroups_GetTie(g_dgr_current_index);
		int count;
		int power = tie ? !!CHANNEL_Get(DGR_FirstRelayChannel() + tie - 1) : DGR_GetRelayState(&count);
		if (power != g_dgr_current->reliable_power) {
			g_dgr_reliable_message_length = 0;
			return;
		}
	}
	if (DGR_TimeReached(now, g_dgr_member_timeout_time)) {
		for (i = 0; i < g_curDGRMembers; i++) {
			if (DGR_MemberCaughtUp(&g_dgrMembers[i])) {
				continue;
			}
			if (i < g_curDGRMembers - 1) {
				memmove(&g_dgrMembers[i], &g_dgrMembers[i + 1],
					(g_curDGRMembers - i - 1) * sizeof(dgrMember_t));
			}
			g_curDGRMembers--;
			i--;
		}
		g_dgr_retry_member_cursor = 0;
	}
	memberCount = g_curDGRMembers;
	startCursor = g_dgr_retry_member_cursor;
	for (visited = 0; visited < memberCount; visited++) {
		i = (startCursor + visited) % memberCount;
		if (!DGR_MemberCaughtUp(&g_dgrMembers[i])) {
			if (!DGR_AddToSendQueueInternal(g_dgr_reliable_message,
				g_dgr_reliable_message_length, g_dgrMembers[i].ip)) {
				// If another group filled the queue, try again after this tick flushes it.
				if (!sent) return;
				break;
			}
			sent = true;
			g_dgrMembers[i].unicast_count++;
			g_dgr_retry_member_cursor = (i + 1) % memberCount;
		}
	}
	if (!sent) {
		g_dgr_reliable_message_length = 0;
		g_dgr_next_ack_check_time = 0;
	} else {
		g_dgr_ack_check_interval *= 2;
		if (g_dgr_ack_check_interval > DGR_ACK_MAX_INTERVAL) {
			g_dgr_ack_check_interval = DGR_ACK_MAX_INTERVAL;
		}
		g_dgr_next_ack_check_time = now + g_dgr_ack_check_interval;
	}
}

#if WINDOWS
void DGR_RunRepliesForTest(uint32_t elapsed) {
	DGR_RunReplies(g_dgr_current->request_time + elapsed);
}

void DGR_SetDiscoveringForTest(bool discovering) {
	if (discovering) {
		DGR_StartDiscovery();
		DGR_RunDiscovery(g_dgr_next_discovery_time);
	} else {
		g_dgr_initial_discovery_remaining = 1;
		DGR_RunDiscovery(g_dgr_next_discovery_time);
	}
}

bool DGR_FirstPacketTargetsForTest(const char *ip) {
	return dgr_pending && dgr_pending->length && dgr_pending->target_ip == inet_addr(ip);
}

void DGR_RunRetryForTest(uint32_t deadline, uint32_t now) {
	g_dgr_next_ack_check_time = deadline;
	g_dgr_member_timeout_time = deadline + DGR_MEMBER_TIMEOUT;
	DGR_RunReliability(now);
}
#endif

// Applying LED values without a light can overwrite ordinary relay channels.
static void DGR_SetOutputCallbacks(dgrDevice_t *dev) {
	dgrCallbacks_t *cbs = &dev->cbs;
#if ENABLE_LED_BASIC
	if (DGR_HasLight()) {
		cbs->processBrightnessPowerOn = DRV_DGR_processBrightnessPowerOn;
		cbs->processLightBrightness = DRV_DGR_processLightBrightness;
		cbs->processLightFixedColor = DRV_DGR_processLightFixedColor;
		cbs->processRGBCW = DRV_DGR_processRGBCW;
	}
#endif
	cbs->processPower = DRV_DGR_processPower;
	// Tasmota multicasts ordinary FULL replies during discovery.
	// Protect a concurrent switch for the probe and its retry.
	if (DGR_IsRelayGroup() && (g_dgr_initial_discovery_remaining ||
		(g_dgr_current->awaiting_status && DGR_TicksToMilliseconds(xTaskGetTickCount())
			- g_dgr_current->power_time < 2 * DGR_DISCOVERY_INTERVAL))) {
		dev->gr.discoveryPowerSource = &g_dgr_current->discovery_power_source;
	}
}

static void DGR_ProcessIncomingPacketLocked(char *msgbuf, int nbytes) {
	dgrDevice_t def;
	bitMessage_t msg;
	char groupName[32];
	uint16_t sequence;
	uint16_t flags;
	dgrMember_t *member;

	if (msgbuf == 0 || nbytes <= 0 || nbytes > MAX_DGR_PACKET) {
		return;
	}

	// Parse the header to get group name, sequence, and flags
	MSG_BeginReading(&msg, (byte*)msgbuf, nbytes);
	if(MSG_CheckAndSkip(&msg, TASMOTA_DEVICEGROUPS_HEADER, strlen(TASMOTA_DEVICEGROUPS_HEADER)) == 0) {
		return;  // Bad header
	}
	if(MSG_ReadString(&msg, groupName, sizeof(groupName)) <= 0) {
		return;  // Failed to read group name
	}
	if (msg.position + 4 > nbytes) {
		return;  // Missing sequence or flags
	}
	sequence = MSG_ReadU16(&msg);
	flags = MSG_ReadU16(&msg);
	if (DGR_SelectGroupByName(groupName) < 0) {
		return;
	}
	// OBK uses FULL_STATUS | DIRECT for solicited relay replies only.
	// A delayed reply must not undo a change after we finish joining.
	if (flags == (DGR_FLAG_FULL_STATUS | DGR_FLAG_DIRECT) && !g_dgr_initial_discovery_remaining) return;
	g_dgr_incoming_flags = flags;
	member = findMember();
	if (member == 0) {
		return;
	}
	/* A peer starts discovery with RESET|STATUS_REQUEST after reboot. Seed its
	 * receive sequence here so its following low-numbered status update is not
	 * rejected as stale state from the previous boot. */
	if (flags & DGR_FLAG_RESET) {
		member->lastSeq = sequence;
		member->received = true;
	}

	// Intercept ACKs before DGR_Parse — update acked_sequence only, never lastSeq
	if (flags == DGR_FLAG_ACK) {
		DGR_HandleIncomingACK(sequence);
		return;
	}

	memset(&def, 0, sizeof(def));
	strcpy_safe(def.gr.groupName, CFG_DeviceGroups_GetNameByIndex(g_dgr_current_index), sizeof(def.gr.groupName));
	def.gr.devGroupShare_In = CFG_DeviceGroups_GetRecvFlags();
	def.gr.devGroupShare_Out = CFG_DeviceGroups_GetSendFlags();
	def.gr.noStatusShare = &g_dgr_no_status_share;
	def.gr.stateIndex = g_dgr_current_index;
	DGR_SetOutputCallbacks(&def);
	def.cbs.processEvent = DRV_DGR_ProcessEvent;
	// Only locally issued DevGroupSend may invoke the command interpreter.
	def.cbs.checkSequence = DGR_CheckSequence;
	def.cbs.sendFullStatus = DRV_DGR_SendFullStatus_Callback;

	// don't send things that result from something we rxed...
	g_inCmdProcessing = 1;
#ifdef DGRLOADMOREDEBUG	
	DRV_DGR_Dump((byte*)msgbuf, nbytes);
#endif
	if (DGR_Parse((byte*)msgbuf, nbytes, &def, (struct sockaddr *)&addr) < 0) {
		g_inCmdProcessing = 0;
		return;
	}

	// Exact ACKs returned above; Tasmota ACKs every other received message except announcements and partial packets.
	if(flags != DGR_FLAG_ANNOUNCEMENT && !(flags & DGR_FLAG_MORE_TO_COME)) {
		byte ackBuffer[64];
		int ackLen = DGR_Quick_FormatACK(ackBuffer, sizeof(ackBuffer), groupName, sequence);
		if(ackLen > 0) {
			DGR_AddToUnicastSendQueue(ackBuffer, ackLen, addr.sin_addr.s_addr);
		}
	}

	g_inCmdProcessing = 0;

}

void DGR_ProcessIncomingPacket(char *msgbuf, int nbytes) {
	if (!DGR_BeginState()) return;
	DGR_ProcessIncomingPacketLocked(msgbuf, nbytes);
	DGR_FinishState();
}

static void DRV_DGR_RunQuickTickLocked() {
	// One extra byte lets us detect oversized datagrams even when recvfrom truncates.
	char msgbuf[MAX_DGR_PACKET + 1];
	socklen_t addrlen;
	int nbytes;
	int i;

	if(g_dgr_socket_receive < 0 || g_dgr_socket_send < 0) {
		return ;
	}
	// Flush local changes, then consume queued switches before sampling replies or retries.
	DGR_FlushSendQueue();
	// NOTE: 'addr' is global, and used in callbacks to determine the member.
	for (i = 0; i < 10; i++) {
		addrlen = sizeof(addr);
		nbytes = recvfrom(
			g_dgr_socket_receive,
			msgbuf,
			sizeof(msgbuf),
			0,
			(struct sockaddr *) &addr,
			&addrlen
		);
		if (nbytes <= 0) {
			break;
		}

		if (g_mySockAddr.sin_addr.s_addr == addr.sin_addr.s_addr) {
			continue;
		}

		g_dgr_stat_received++;

		// IMPORTANT: do not call inet_ntoa if log level is not extradebug...
		if (g_loglevel >= LOG_EXTRADEBUG) {
			addLogAdv(LOG_EXTRADEBUG, LOG_FEATURE_DGR, "Received %i bytes from %s", nbytes, inet_ntoa(((struct sockaddr_in *)&addr)->sin_addr));
		}

		DGR_ProcessIncomingPacketLocked(msgbuf, nbytes);
	}
	if (i) DGR_FlushSendQueue();
	{
		uint32_t now = DGR_TicksToMilliseconds(xTaskGetTickCount());
		int groupIndex;
		for (groupIndex = 0; groupIndex < CFG_DEVICE_GROUP_MAX; groupIndex++) {
			if (!CFG_DeviceGroups_GetNameByIndex(groupIndex)[0]) continue;
			if (!DGR_SelectGroup(groupIndex)) continue;
			DGR_RunDiscovery(now);
			// A full queue can drop the final change in a burst. Rebuild from live state.
			if (g_dgr_current->status_pending && !g_dgr_initial_discovery_remaining) {
				DGR_SendFullStatus(CFG_DeviceGroups_GetNameByIndex(groupIndex), 0);
			} else {
				DGR_RunReliability(now);
			}
			DGR_RunReplies(now);
		}
	}
	DGR_FlushSendQueue();
}

void DRV_DGR_RunQuickTick() {
	if (!DGR_BeginState()) return;
	DRV_DGR_RunQuickTickLocked();
	DGR_FinishState();
}
void DRV_DGR_Shutdown()
{
	if(g_dgr_socket_receive>=0) {
#if WINDOWS
		closesocket(g_dgr_socket_receive);
#else
		close(g_dgr_socket_receive);
#endif
		g_dgr_socket_receive = -1;
	}
	if (g_dgr_socket_send >= 0) {
#if WINDOWS
		closesocket(g_dgr_socket_send);
#else
		close(g_dgr_socket_send);
#endif
		g_dgr_socket_send = -1;
	}
	dgr_retry_time_left = 5;
	if (g_mutex && xSemaphoreTake(g_mutex, 10)) {
		g_dgrActive = false;
		g_stopPending = true;
		if (!g_busy && g_stateMutex && xSemaphoreTake(g_stateMutex, 0)) {
			DGR_ClearState();
			xSemaphoreGive(g_stateMutex);
		}
		xSemaphoreGive(g_mutex);
	}
}

void DRV_DGR_AppendInformationToHTTPIndexPage(http_request_t* request, int bPreState) {
	if (bPreState){
		return;
	}
	hprintf255(request, "<h4>DGR received: %i, send: %i</h4>", g_dgr_stat_received, g_dgr_stat_sent);
}
// DGR_SendPower testSocket 1 1
// DGR_SendPower stringGroupName integerChannelValues integerChannelsCount
commandResult_t CMD_DGR_SendPower(const void *context, const char *cmd, const char *args, int flags) {
	const char *groupName;
	int channelValues;
	int channelsCount;

	Tokenizer_TokenizeString(args,0);
	// following check must be done after 'Tokenizer_TokenizeString',
	// so we know arguments count in Tokenizer. 'cmd' argument is
	// only for warning display
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 3)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	groupName = Tokenizer_GetArg(0);
	channelValues = Tokenizer_GetArgInteger(1);
	channelsCount = Tokenizer_GetArgInteger(2);

	DRV_DGR_Send_Power(groupName,channelValues,channelsCount, false);
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"CMD_DGR_SendPower: sent message to group %s",groupName);

	return CMD_RES_OK;
}
void DRV_DGR_OnLedDimmerChange(int iVal) {
	//addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_OnLedDimmerChange: called");
	if (g_dgr_socket_receive < 0) {
		return;
	}
	// if this send is as a result of use RXing something, 
	// don't send it....
	if (g_inCmdProcessing) {
		return;
	}
	if ((CFG_DeviceGroups_GetSendFlags() & DGR_SHARE_LIGHT_BRI) == 0) {

		return;
	}
	DRV_DGR_Send_Brightness(CFG_DeviceGroups_GetName(), Val100ToVal255(iVal), true);
}

void DRV_DGR_OnLedFinalColorsChange(byte rgbcw[5]) {
	//addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DRV_DGR_OnLedFinalColorsChange: called");
	if (g_dgr_socket_receive < 0) {
		return;
	}
	// if this send is as a result of use RXing something, 
	// don't send it....
	if (g_inCmdProcessing) {
		return;
	}
	if ((CFG_DeviceGroups_GetSendFlags() & DGR_SHARE_LIGHT_COLOR) == 0) {

		return;
	}
	DRV_DGR_Send_RGBCW(CFG_DeviceGroups_GetName(), rgbcw, true);
}


void DRV_DGR_OnLedEnableAllChange(int iVal) {
	if(g_dgr_socket_receive < 0) {
		return;
	}
	// if this send is as a result of use RXing something, 
	// don't send it....
	if (g_inCmdProcessing){
		return;
	}

	if((CFG_DeviceGroups_GetSendFlags() & DGR_SHARE_POWER)==0) {

		return;
	}

	DRV_DGR_Send_Power(CFG_DeviceGroups_GetName(), iVal, 1, true);
}
void DRV_DGR_OnChannelChanged(int ch, int value) {
	int channelValues;
	int channelsCount;
	const char *groupName;
	int firstChannelOffset;
	int groupIndex;
	int relayNumber;

	if(g_dgr_socket_receive < 0) {
		return;
	}
	// if this send is as a result of use RXing something, 
	// don't send it....
	if (g_inCmdProcessing){
		return;
	}

	if((CFG_DeviceGroups_GetSendFlags() & DGR_SHARE_POWER)==0) {

		return;
	}
	groupName = CFG_DeviceGroups_GetNameByIndex(0);

	firstChannelOffset = DGR_FirstRelayChannel();
	relayNumber = ch - firstChannelOffset + 1;
	for (groupIndex = 0; groupIndex < CFG_DEVICE_GROUP_MAX; groupIndex++) {
		int tie = CFG_DeviceGroups_GetTie(groupIndex);
		const char *tiedGroup = CFG_DeviceGroups_GetNameByIndex(groupIndex);
		if (tie > 0 && tie == relayNumber && tiedGroup[0]) {
			DRV_DGR_Send_Power(tiedGroup, value ? 1 : 0, 1, true);
		}
	}
	if (CFG_DeviceGroups_GetTie(0) > 0) return;


	channelValues = DGR_GetRelayState(&channelsCount);
	if(channelsCount > 0 && groupName[0]){
		DRV_DGR_Send_Power(groupName,channelValues,channelsCount, true);
	}
}
// DGR_SendBrightness roomLEDstrips 128
// DGR_SendBrightness stringGroupName integerBrightness
commandResult_t CMD_DGR_SendBrightness(const void *context, const char *cmd, const char *args, int flags) {
	const char *groupName;
	int brightness;

	Tokenizer_TokenizeString(args,0);
	// following check must be done after 'Tokenizer_TokenizeString',
	// so we know arguments count in Tokenizer. 'cmd' argument is
	// only for warning display
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 2)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	groupName = Tokenizer_GetArg(0);
	brightness = Tokenizer_GetArgInteger(1);

	DRV_DGR_Send_Brightness(groupName,brightness, false);
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DGR_SendBrightness: sent message to group %s",groupName);

	return CMD_RES_OK;
}
// DGR_SendRGBCW roomLEDstrips 255 0 0
// DGR_SendRGBCW stringGroupName r g b
// Alternate usage:
// DGR_SendRGBCW roomLEDstrips FF00BB
commandResult_t CMD_DGR_SendRGBCW(const void *context, const char *cmd, const char *args, int flags) {
	const char *groupName;
	byte rgbcw[5];
	const char *c;
	int i;
	char tmp[3];
	int val = 0;

	Tokenizer_TokenizeString(args,0);
	// following check must be done after 'Tokenizer_TokenizeString',
	// so we know arguments count in Tokenizer. 'cmd' argument is
	// only for warning display
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 2)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	groupName = Tokenizer_GetArg(0);
	if (Tokenizer_GetArgsCount() == 2) {
		c = Tokenizer_GetArg(1);
		if (*c == '#')
			c++;
		i = 0;
		while (*c && i < 5) {
			int r;
			tmp[0] = *(c++);
			if (!*c)
				break;
			tmp[1] = *(c++);
			tmp[2] = '\0';
			r = sscanf(tmp, "%x", &val);
			rgbcw[i] = val;
			i++;
		}
	}
	else {
		rgbcw[0] = Tokenizer_GetArgInteger(1);
		rgbcw[1] = Tokenizer_GetArgInteger(2);
		rgbcw[2] = Tokenizer_GetArgInteger(3);
		rgbcw[3] = Tokenizer_GetArgInteger(4);
		rgbcw[4] = Tokenizer_GetArgInteger(5);
	}

	DRV_DGR_Send_RGBCW(groupName,rgbcw, false);
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR,"DGR_SendRGBCW: sent message to group %s",groupName);

	return CMD_RES_OK;
}
// CMD_DGR_SendFixedColor stringGroupName tasmotaColorIndex
commandResult_t CMD_DGR_SendFixedColor(const void *context, const char *cmd, const char *args, int flags) {
	const char *groupName;
	int colorIndex;

	Tokenizer_TokenizeString(args, 0);
	// following check must be done after 'Tokenizer_TokenizeString',
	// so we know arguments count in Tokenizer. 'cmd' argument is
	// only for warning display
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 2)) {
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	}
	groupName = Tokenizer_GetArg(0);
	colorIndex = Tokenizer_GetArgInteger(1);

	DRV_DGR_Send_FixedColor(groupName, colorIndex);
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "CMD_DGR_SendFixedColor: sent message to group %s", groupName);

	return CMD_RES_OK;
}

// CMD_ExecuteCommandArgs dispatches numbered commands to their base name
// and passes the original spelling. Avoid 16 permanent command allocations.
static int DGR_CommandIndex(const char *cmd) {
	while (*cmd && (*cmd < '0' || *cmd > '9')) cmd++;
	if (!*cmd) return 0;
	if (cmd[1] || *cmd < '1' || *cmd >= '1' + CFG_DEVICE_GROUP_MAX) return -1;
	return *cmd - '1';
}

static commandResult_t CMD_DGR_DevGroupSendLocked(const void *context, const char *cmd, const char *args, int flags) {
	byte message[MAX_DGR_PACKET];
	dgrDevice_t def;
	int len;
	const char *groupName;
	int groupIndex = DGR_CommandIndex(cmd);
	if (groupIndex < 0) return CMD_RES_BAD_ARGUMENT;
	groupName = CFG_DeviceGroups_GetNameByIndex(groupIndex);
	if (!groupName || !groupName[0] || !args || !args[0]) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	if (!DGR_SelectGroup(groupIndex)) return CMD_RES_ERROR;
	/* Tasmota reserves "DevGroupSend 1" for publishing every current item. */
	if (strcmp(args, "1") == 0) {
		g_dgr_no_status_share = 0;
		DGR_SendFullStatus(groupName, 0);
		return CMD_RES_OK;
	}
	len = DGR_Quick_FormatCommand(message, sizeof(message), groupName, g_dgr_send_seq, groupIndex, args);
	if (len <= 0) return CMD_RES_BAD_ARGUMENT;
	if (!DGR_AddToSendQueueInternal(message, len, 0)) return CMD_RES_ERROR;
	DGR_RecordReliableMessage(message, len, g_dgr_send_seq, -1);
	g_dgr_send_seq++;
	if (!g_dgr_send_seq) g_dgr_send_seq = 1;

	/* Tasmota's DevGroupSend applies the update locally as well. */
	memset(&def, 0, sizeof(def));
	strcpy_safe(def.gr.groupName, groupName, sizeof(def.gr.groupName));
	def.gr.devGroupShare_In = 0xFFFFFFFF;
	def.gr.noStatusShare = &g_dgr_no_status_share;
	def.gr.local = true;
	def.gr.stateIndex = groupIndex;
	DGR_SetOutputCallbacks(&def);
	def.cbs.processEvent = DRV_DGR_ProcessEvent;
	def.cbs.processCommand = DRV_DGR_ProcessTextCommand;
	g_inCmdProcessing = 1;
	DGR_Parse(message, len, &def, (struct sockaddr *)&g_mySockAddr);
	g_inCmdProcessing = 0;
	return CMD_RES_OK;
}

static commandResult_t CMD_DGR_DevGroupSend(const void *context, const char *cmd, const char *args, int flags) {
	commandResult_t result;
	if (!DGR_BeginState()) return CMD_RES_ERROR;
	result = CMD_DGR_DevGroupSendLocked(context, cmd, args, flags);
	DGR_FinishState();
	return result;
}

bool DRV_DGR_ConfigureGroup(int index, const char *name, int tie) {
	bool active = g_dgrActive;
	if (index < 0 || index >= CFG_DEVICE_GROUP_MAX || tie < -1 || tie > 24) return false;
	if (active && !DGR_BeginState()) return false;
	if ((name && strcmp(CFG_DeviceGroups_GetNameByIndex(index), name))
		|| (tie >= 0 && tie != CFG_DeviceGroups_GetTie(index))) {
		if (active) {
			dgrPacket_t *p;
			// Discard queued traffic for the old mapping only.
			if (!xSemaphoreTake(g_mutex, 10)) {
				DGR_FinishState();
				return false;
			}
			for (p = dgr_pending; p; p = p->next) {
				if (p->group_index == index) p->length = 0;
			}
			xSemaphoreGive(g_mutex);
			DGR_ReleaseGroup(index);
		}
		if (name) CFG_DeviceGroups_SetNameByIndex(index, name);
		if (tie >= 0) CFG_DeviceGroups_SetTie(index, tie);
		if (active && CFG_DeviceGroups_GetNameByIndex(index)[0] && DGR_SelectGroup(index)
			&& g_dgr_socket_receive >= 0 && g_dgr_socket_send >= 0) DGR_StartDiscovery();
	}
	if (active) DGR_FinishState();
	return true;
}

static commandResult_t CMD_DGR_DevGroupName(const void *context, const char *cmd, const char *args, int flags) {
	int index = DGR_CommandIndex(cmd);
	if (index < 0) return CMD_RES_BAD_ARGUMENT;
	if (args && args[0]) {
		const char *name = (!strcmp(args, "0") || !strcmp(args, "\"")) ? "" : args;
		if (!DRV_DGR_ConfigureGroup(index, name, -1)) return CMD_RES_ERROR;
		CFG_Save_IfThereArePendingChanges();
	}
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DevGroupName%u %s", index + 1, CFG_DeviceGroups_GetNameByIndex(index));
	return CMD_RES_OK;
}

static commandResult_t CMD_DGR_DevGroupTie(const void *context, const char *cmd, const char *args, int flags) {
	int groupIndex = DGR_CommandIndex(cmd);
	if (groupIndex < 0) return CMD_RES_BAD_ARGUMENT;
	if (args && args[0]) {
		int relay = strtol(args, 0, 0);
		if (relay < 0 || relay > 24) return CMD_RES_BAD_ARGUMENT;
		if (!DRV_DGR_ConfigureGroup(groupIndex, NULL, relay)) return CMD_RES_ERROR;
		CFG_Save_IfThereArePendingChanges();
	}
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DevGroupTie%u %u", groupIndex + 1, CFG_DeviceGroups_GetTie(groupIndex));
	return CMD_RES_OK;
}

static commandResult_t CMD_DGR_DevGroupShare(const void *context, const char *cmd, const char *args, int flags) {
	char *end;
	uint32_t shareIn;
	uint32_t shareOut;
	if (args && args[0]) {
		shareIn = strtoul(args, &end, 0);
		while (*end == ' ' || *end == ',') end++;
		shareOut = *end ? strtoul(end, 0, 0) : shareIn;
		CFG_DeviceGroups_SetRecvFlags(shareIn);
		CFG_DeviceGroups_SetSendFlags(shareOut);
		CFG_Save_IfThereArePendingChanges();
	}
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DevGroupShare In=%08X Out=%08X",
		CFG_DeviceGroups_GetRecvFlags(), CFG_DeviceGroups_GetSendFlags());
	return CMD_RES_OK;
}

static commandResult_t CMD_DGR_DevGroupStatusLocked(const void *context, const char *cmd, const char *args, int flags) {
	int i;
	int groupIndex = DGR_CommandIndex(cmd);
	if (groupIndex < 0) return CMD_RES_BAD_ARGUMENT;
	if (!CFG_DeviceGroups_GetNameByIndex(groupIndex)[0]) {
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DevGroupStatus Index=%u unconfigured", groupIndex + 1);
		return CMD_RES_OK;
	}
	if (!DGR_SelectGroup(groupIndex)) return CMD_RES_ERROR;
	addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "DevGroupStatus Index=%u GroupName=%s MessageSeq=%u MemberCount=%i",
		groupIndex + 1, CFG_DeviceGroups_GetNameByIndex(groupIndex), g_dgr_send_seq, g_curDGRMembers);
	for (i = 0; i < g_curDGRMembers; i++) {
		struct in_addr memberAddress;
		memberAddress.s_addr = g_dgrMembers[i].ip;
		addLogAdv(LOG_INFO, LOG_FEATURE_DGR, "Member %s ResendCount=%u LastRcvdSeq=%u LastAckedSeq=%u",
			inet_ntoa(memberAddress), (unsigned int)g_dgrMembers[i].unicast_count,
			g_dgrMembers[i].lastSeq, g_dgrMembers[i].acked_sequence);
	}
	return CMD_RES_OK;
}

static commandResult_t CMD_DGR_DevGroupStatus(const void *context, const char *cmd, const char *args, int flags) {
	commandResult_t result;
	if (!DGR_BeginState()) return CMD_RES_ERROR;
	result = CMD_DGR_DevGroupStatusLocked(context, cmd, args, flags);
	DGR_FinishState();
	return result;
}

void DRV_DGR_Init()
{
	int groupIndex;
	if (!g_mutex) g_mutex = xSemaphoreCreateMutex();
	if (!g_stateMutex) g_stateMutex = xSemaphoreCreateMutex();
	if (!g_mutex || !g_stateMutex || !xSemaphoreTake(g_stateMutex, 10)) return;
	if (!xSemaphoreTake(g_mutex, 10)) {
		xSemaphoreGive(g_stateMutex);
		return;
	}
	if (g_busy) {
		xSemaphoreGive(g_mutex);
		xSemaphoreGive(g_stateMutex);
		return;
	}
	DGR_ClearState();
	g_dgrActive = true;
	g_busy = true;
	xSemaphoreGive(g_mutex);

	DRV_DGR_CreateSocket_Receive();
	DRV_DGR_CreateSocket_Send();

	for (groupIndex = 0; groupIndex < CFG_DEVICE_GROUP_MAX; groupIndex++) {
		if (!CFG_DeviceGroups_GetNameByIndex(groupIndex)[0]) continue;
		if (!DGR_SelectGroup(groupIndex)) continue;
		if (g_dgr_socket_receive >= 0 && g_dgr_socket_send >= 0) DGR_StartDiscovery();
	}

	//cmddetail:{"name":"DGR_SendPower","args":"[GroupName][ChannelValues][ChannelsCount]",
	//cmddetail:"descr":"Sends a POWER message to given Tasmota Device Group with no reliability. Requires no prior setup and can control any group, but won't retransmit.",
	//cmddetail:"fn":"CMD_DGR_SendPower","file":"driver/drv_tasmotaDeviceGroups.c","requires":"",
	//cmddetail:"examples":""}
    CMD_RegisterCommand("DGR_SendPower", CMD_DGR_SendPower, NULL);
	//cmddetail:{"name":"DGR_SendBrightness","args":"[GroupName][Brightness]",
	//cmddetail:"descr":"Sends a Brightness message to given Tasmota Device Group with no reliability. Requires no prior setup and can control any group, but won't retransmit.",
	//cmddetail:"fn":"CMD_DGR_SendBrightness","file":"driver/drv_tasmotaDeviceGroups.c","requires":"",
	//cmddetail:"examples":""}
    CMD_RegisterCommand("DGR_SendBrightness", CMD_DGR_SendBrightness, NULL);
	//cmddetail:{"name":"DGR_SendRGBCW","args":"[GroupName][HexRGBCW]",
	//cmddetail:"descr":"Sends a RGBCW message to given Tasmota Device Group with no reliability. Requires no prior setup and can control any group, but won't retransmit. You can use this command in two ways, first is like DGR_SendRGBCW GroupName 255 255 0, etc, second is DGR_SendRGBCW GroupName FF00FF00 etc etc.",
	//cmddetail:"fn":"CMD_DGR_SendRGBCW","file":"driver/drv_tasmotaDeviceGroups.c","requires":"",
	//cmddetail:"examples":""}
    CMD_RegisterCommand("DGR_SendRGBCW", CMD_DGR_SendRGBCW, NULL);
	//cmddetail:{"name":"DGR_SendFixedColor","args":"[GroupName][TasColorIndex]",
	//cmddetail:"descr":"Sends a FixedColor message to given Tasmota Device Group with no reliability. Requires no prior setup and can control any group, but won't retransmit.",
	//cmddetail:"fn":"CMD_DGR_SendFixedColor","file":"driver/drv_tasmotaDeviceGroups.c","requires":"",
	//cmddetail:"examples":""}
	CMD_RegisterCommand("DGR_SendFixedColor", CMD_DGR_SendFixedColor, NULL);
	CMD_RegisterCommand("DevGroupSend", CMD_DGR_DevGroupSend, NULL);
	CMD_RegisterCommand("DevGroupName", CMD_DGR_DevGroupName, NULL);
	CMD_RegisterCommand("DevGroupShare", CMD_DGR_DevGroupShare, NULL);
	CMD_RegisterCommand("DevGroupStatus", CMD_DGR_DevGroupStatus, NULL);
	CMD_RegisterCommand("DevGroupTie", CMD_DGR_DevGroupTie, NULL);
	DGR_FinishState();
}
