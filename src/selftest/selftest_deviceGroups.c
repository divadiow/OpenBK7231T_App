#ifdef WINDOWS

#include "selftest_local.h"
#include "../driver/drv_local.h"
#include "../driver/drv_public.h"
#include "../devicegroups/deviceGroups_local.h"
#include "../bitmessage/bitmessage_public.h"

void DGR_AddToSendQueue(byte *data, int len);
void DGR_FlushSendQueue(void);
int DGR_GetPendingPacketCountForTest(void);
int DGR_GetPendingPacketByteForTest(int packetIndex, int byteIndex);
int DGR_GetMemberCountForTest(void);
int DGR_AllocatedGroupsForTest(void);
int DGR_IsTimeReachedForTest(uint32_t now, uint32_t deadline);
int DGR_IsSequenceNewerForTest(uint16_t sequence, uint16_t previous);
uint32_t DGR_TicksToMillisecondsForTest(uint32_t ticks);
void SIM_SendFakeDGRPowerPacketToSelf(const char *groupName, int seq, int powerBits, int powerCount);

static int sim_fakeSeq = 1;
static int dgrTestFade;
static int dgrTestSpeed;
static int dgrTestScheme;
static int dgrTestLow;
static int dgrTestHigh;

static void DGR_TestFade(byte value) { dgrTestFade = value; }
static void DGR_TestSpeed(byte value) { dgrTestSpeed = value; }
static void DGR_TestScheme(byte value) { dgrTestScheme = value; }
static void DGR_TestLow(byte value) { dgrTestLow = value; }
static void DGR_TestHigh(byte value) { dgrTestHigh = value; }

static void Test_DeviceGroups_TruncatedItems(void) {
	byte buffer[64];
	bitMessage_t msg;
	dgrDevice_t device;
	struct sockaddr_in source;
	int len;

	memset(&device, 0, sizeof(device));
	memset(&source, 0, sizeof(source));
	strcpy_safe(device.gr.groupName, "parse-test", sizeof(device.gr.groupName));

	MSG_BeginWriting(&msg, buffer, sizeof(buffer));
	MSG_WriteBytes(&msg, "TASMOTA_DGR", 11);
	MSG_WriteString(&msg, "parse-test");
	MSG_WriteU16(&msg, 1);
	MSG_WriteU16(&msg, 0);
	MSG_WriteByte(&msg, 128); /* DGR_ITEM_POWER without its four-byte value */
	len = msg.position;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == -2);

	MSG_BeginWriting(&msg, buffer, sizeof(buffer));
	MSG_WriteBytes(&msg, "TASMOTA_DGR", 11);
	MSG_WriteString(&msg, "parse-test");
	MSG_WriteU16(&msg, 2);
	MSG_WriteU16(&msg, 0);
	MSG_WriteByte(&msg, 193); /* DGR_ITEM_COMMAND */
	MSG_WriteByte(&msg, 10);  /* Declared data is longer than the packet. */
	MSG_WriteByte(&msg, 'x');
	len = msg.position;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == -2);

	MSG_BeginWriting(&msg, buffer, sizeof(buffer));
	MSG_WriteBytes(&msg, "TASMOTA_DGR", 11);
	MSG_WriteString(&msg, "parse-test");
	MSG_WriteU16(&msg, 3);
	MSG_WriteU16(&msg, 0);
	MSG_WriteByte(&msg, 128); /* DGR_ITEM_POWER */
	MSG_Write3Bytes(&msg, 0);
	MSG_WriteByte(&msg, 25);  /* Power payload contains only 24 state bits. */
	MSG_WriteByte(&msg, 0);
	len = msg.position;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == -2);
}

static void Test_DeviceGroups_QueueSaturation(void) {
	byte packet[] = { 0, 2, 3 };
	int i;

	DGR_FlushSendQueue();
	for (i = 0; i < 8; i++) {
		packet[0] = i;
		DGR_AddToSendQueue(packet, sizeof(packet));
	}
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 8);
	for (i = 0; i < 8; i++) {
		SELFTEST_ASSERT(DGR_GetPendingPacketByteForTest(i, 0) == i);
	}
	DGR_AddToSendQueue(packet, sizeof(packet));
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 8);
	DGR_FlushSendQueue();
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	DGR_AddToSendQueue(packet, sizeof(packet));
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 1);
	DGR_FlushSendQueue();
}

static void Test_DeviceGroups_FullStatusFormat(void) {
	byte buffer[128];
	byte rgbcw[5] = { 1, 2, 3, 4, 5 };
	bitMessage_t msg;
	char groupName[32];
	int len;

	len = DGR_Quick_FormatFullStatus(buffer, sizeof(buffer), "status-test", 42, false,
		5, 3, DGR_SHARE_POWER | DGR_SHARE_LIGHT_BRI | DGR_SHARE_LIGHT_SCHEME | DGR_SHARE_LIGHT_COLOR,
		0, 127, 2, rgbcw);
	SELFTEST_ASSERT(len > 0);
	MSG_BeginReading(&msg, buffer, len);
	SELFTEST_ASSERT(MSG_CheckAndSkip(&msg, "TASMOTA_DGR", 11) == 11);
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == 11);
	SELFTEST_ASSERT(strcmp(groupName, "status-test") == 0);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 42);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 4);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 129);
	SELFTEST_ASSERT(MSG_Read3Bytes(&msg) == 0);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 0);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 128);
	SELFTEST_ASSERT(MSG_Read3Bytes(&msg) == 5);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 3);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 5);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 127);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 6);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 2);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 224);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 6);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 1);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 2);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 3);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 4);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 5);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) > 0);
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 0);
}

static void Test_DeviceGroups_HeaderOnlyMessages(void) {
	byte buffer[64];
	bitMessage_t msg;
	char groupName[32];
	int len;

	len = DGR_Quick_FormatACK(buffer, sizeof(buffer), "header-test", 7);
	MSG_BeginReading(&msg, buffer, len);
	SELFTEST_ASSERT(MSG_CheckAndSkip(&msg, "TASMOTA_DGR", 11) == 11);
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == 11);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 7);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 8);
	SELFTEST_ASSERT(MSG_EOF(&msg));

	len = DGR_Quick_FormatAnnouncement(buffer, sizeof(buffer), "header-test", 7);
	MSG_BeginReading(&msg, buffer, len);
	SELFTEST_ASSERT(MSG_CheckAndSkip(&msg, "TASMOTA_DGR", 11) == 11);
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == 11);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 7);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 64);
	SELFTEST_ASSERT(MSG_EOF(&msg));

	len = DGR_Quick_FormatStatusRequestWithFlags(buffer, sizeof(buffer), "header-test", 7,
		1 | 2);
	MSG_BeginReading(&msg, buffer, len);
	SELFTEST_ASSERT(MSG_CheckAndSkip(&msg, "TASMOTA_DGR", 11) == 11);
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == 11);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 7);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 3);
	SELFTEST_ASSERT(MSG_EOF(&msg));
}

static void Test_DeviceGroups_CommandFormatAndExtendedItems(void) {
	byte buffer[128];
	bitMessage_t msg;
	dgrDevice_t device;
	struct sockaddr_in source;
	uint32_t noStatusShare = 0;
	char groupName[32];
	int len;

	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "command-test", 55, 0,
		"3=1 4=9 6=2 8=20 9=80 192=hello\\ world 224=#010203040506");
	SELFTEST_ASSERT(len > 0);
	MSG_BeginReading(&msg, buffer, len);
	SELFTEST_ASSERT(MSG_CheckAndSkip(&msg, "TASMOTA_DGR", 11) == 11);
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == 12);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 55);
	SELFTEST_ASSERT(MSG_ReadU16(&msg) == 0);

	memset(&device, 0, sizeof(device));
	memset(&source, 0, sizeof(source));
	strcpy_safe(device.gr.groupName, "command-test", sizeof(device.gr.groupName));
	device.gr.devGroupShare_In = 0xFFFFFFFF;
	device.gr.noStatusShare = &noStatusShare;
	device.cbs.processLightFade = DGR_TestFade;
	device.cbs.processLightSpeed = DGR_TestSpeed;
	device.cbs.processLightScheme = DGR_TestScheme;
	device.cbs.processBrightnessPresetLow = DGR_TestLow;
	device.cbs.processBrightnessPresetHigh = DGR_TestHigh;
	dgrTestFade = dgrTestSpeed = dgrTestScheme = dgrTestLow = dgrTestHigh = 0;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);
	SELFTEST_ASSERT(dgrTestFade == 1);
	SELFTEST_ASSERT(dgrTestSpeed == 9);
	SELFTEST_ASSERT(dgrTestScheme == 2);
	SELFTEST_ASSERT(dgrTestLow == 20);
	SELFTEST_ASSERT(dgrTestHigh == 80);
}

static void Test_DeviceGroups_NoShareItemFlag(void) {
	byte buffer[128];
	dgrDevice_t device;
	struct sockaddr_in source;
	uint32_t noStatusShare = 0;
	int len;
	memset(&device, 0, sizeof(device));
	memset(&source, 0, sizeof(source));
	strcpy_safe(device.gr.groupName, "noshare-test", sizeof(device.gr.groupName));
	device.gr.devGroupShare_In = DGR_SHARE_LIGHT_BRI;
	device.gr.noStatusShare = &noStatusShare;
	device.cbs.processLightBrightness = DGR_TestFade;
	dgrTestFade = 0;
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "noshare-test", 1, 0, "5=N77");
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);
	SELFTEST_ASSERT(dgrTestFade == 0);
	SELFTEST_ASSERT(noStatusShare & DGR_SHARE_LIGHT_BRI);
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "noshare-test", 2, 0, "5=88");
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);
	SELFTEST_ASSERT(dgrTestFade == 88);
	SELFTEST_ASSERT((noStatusShare & DGR_SHARE_LIGHT_BRI) == 0);
}

static void Test_DeviceGroups_CommandStateIsPerGroup(void) {
	byte buffer[128];
	dgrDevice_t device;
	struct sockaddr_in source;
	uint32_t noStatusShare = 0;
	int len;

	memset(&device, 0, sizeof(device));
	memset(&source, 0, sizeof(source));
	strcpy_safe(device.gr.groupName, "state-test", sizeof(device.gr.groupName));
	device.gr.devGroupShare_In = DGR_SHARE_LIGHT_BRI;
	device.gr.noStatusShare = &noStatusShare;
	device.cbs.processLightBrightness = DGR_TestFade;

	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "state-test", 1, 0, "5=10");
	SELFTEST_ASSERT(len > 0);
	device.gr.stateIndex = 0;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "state-test", 1, 1, "5=20");
	SELFTEST_ASSERT(len > 0);
	device.gr.stateIndex = 1;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);

	device.gr.stateIndex = 0;
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "state-test", 2, 0, "5=@+1");
	dgrTestFade = 0;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);
	SELFTEST_ASSERT(dgrTestFade == 11);

	device.gr.stateIndex = 1;
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "state-test", 2, 1, "5=@+1");
	dgrTestFade = 0;
	SELFTEST_ASSERT(DGR_Parse(buffer, len, &device, (struct sockaddr *)&source) == 0);
	SELFTEST_ASSERT(dgrTestFade == 21);
}

static void Test_DeviceGroups_MultipleGroupsAndTies(void) {
	SIM_ClearOBK(0);
	CFG_DeviceGroups_SetNameByIndex(0, "relay-one");
	CFG_DeviceGroups_SetNameByIndex(1, "relay-two");
	CFG_DeviceGroups_SetNameByIndex(2, "");
	CFG_DeviceGroups_SetNameByIndex(3, "");
	CFG_DeviceGroups_SetTie(0, 1);
	CFG_DeviceGroups_SetTie(1, 2);
	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CFG_DeviceGroups_SetSendFlags(DGR_SHARE_POWER);
	SELFTEST_ASSERT(strcmp(CFG_DeviceGroups_GetNameByIndex(0), "relay-one") == 0);
	SELFTEST_ASSERT(strcmp(CFG_DeviceGroups_GetNameByIndex(1), "relay-two") == 0);
	SELFTEST_ASSERT(CFG_DeviceGroups_GetTie(0) == 1);
	SELFTEST_ASSERT(CFG_DeviceGroups_GetTie(1) == 2);
	SELFTEST_ASSERT(CFG_DeviceGroups_GetCount() == 2);

	PIN_SetPinRoleForPinIndex(9, IOR_Relay);
	PIN_SetPinChannelForPinIndex(9, 1);
	PIN_SetPinRoleForPinIndex(10, IOR_Relay);
	PIN_SetPinChannelForPinIndex(10, 2);
	CHANNEL_Set(1, 0, 0);
	CHANNEL_Set(2, 0, 0);
	CMD_ExecuteCommand("startDriver DGR", 0);
	SIM_SendFakeDGRPowerPacketToSelf("relay-two", 10, 1, 1);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT_CHANNEL(2, 1);
	/* Per-group sequence tracking must accept the same sequence from the same IP. */
	SIM_SendFakeDGRPowerPacketToSelf("relay-one", 10, 1, 1);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	SELFTEST_ASSERT_CHANNEL(2, 1);
}

static void Test_DeviceGroups_ACKGroupFiltering(void) {
	byte buffer[64];
	int initialMembers;
	int len;

	SIM_ClearOBK(0);
	CFG_DeviceGroups_SetName("ack-test");
	CMD_ExecuteCommand("startDriver DGR", 0);
	DGR_SpoofNextDGRPacketSource("192.168.0.124");
	initialMembers = DGR_GetMemberCountForTest();
	len = DGR_Quick_FormatACK(buffer, sizeof(buffer), "another-group", 10);
	DGR_ProcessIncomingPacket((char*)buffer, len);
	SELFTEST_ASSERT(DGR_GetMemberCountForTest() == initialMembers);
	len = DGR_Quick_FormatACK(buffer, sizeof(buffer), "ACK-test", 10);
	DGR_ProcessIncomingPacket((char*)buffer, len);
	SELFTEST_ASSERT(DGR_GetMemberCountForTest() == initialMembers);
	len = DGR_Quick_FormatACK(buffer, sizeof(buffer), "ack-test", 10);
	DGR_ProcessIncomingPacket((char*)buffer, len);
	SELFTEST_ASSERT(DGR_GetMemberCountForTest() == initialMembers + 1);
}

static void Test_DeviceGroups_WrapSafeTimer(void) {
	SELFTEST_ASSERT(DGR_IsTimeReachedForTest(100, 100));
	SELFTEST_ASSERT(DGR_IsTimeReachedForTest(101, 100));
	SELFTEST_ASSERT(!DGR_IsTimeReachedForTest(99, 100));
	SELFTEST_ASSERT(DGR_IsTimeReachedForTest(5, 0xFFFFFFF0));
	SELFTEST_ASSERT(!DGR_IsTimeReachedForTest(0xFFFFFFF0, 5));
	SELFTEST_ASSERT(DGR_TicksToMillisecondsForTest(10) == 10 * portTICK_PERIOD_MS);
}

static void Test_DeviceGroups_WrapSafeSequence(void) {
	SELFTEST_ASSERT(!DGR_IsSequenceNewerForTest(0, 0));
	SELFTEST_ASSERT(DGR_IsSequenceNewerForTest(101, 100));
	SELFTEST_ASSERT(!DGR_IsSequenceNewerForTest(100, 100));
	SELFTEST_ASSERT(!DGR_IsSequenceNewerForTest(99, 100));
	SELFTEST_ASSERT(DGR_IsSequenceNewerForTest(1, 0xFFFF));
}

void SIM_SendFakeDGRPowerPacketToSelf(const char *groupName, int seq, int powerBits, int powerCount) {
	byte buffer[256];
	int len;

	len = DGR_Quick_FormatPowerState(buffer, sizeof(buffer), groupName, seq, 0, powerBits, powerCount);

	DGR_SpoofNextDGRPacketSource("192.168.0.123");
	DGR_ProcessIncomingPacket((char*)buffer, len);
}

void SIM_SendFakeDGRBrightnessPacketToSelf(const char *groupName, int seq, byte brightness) {
	byte buffer[256];
	int len;

	len = DGR_Quick_FormatBrightness(buffer, sizeof(buffer), groupName, seq, 0, brightness);

	DGR_SpoofNextDGRPacketSource("192.168.0.123");
	DGR_ProcessIncomingPacket((char*)buffer, len);
}

void SIM_SendFakeDGRBrightnessPacketToSelf_Next(const char *groupName, byte brightness) {

	sim_fakeSeq++;

	SIM_SendFakeDGRBrightnessPacketToSelf(groupName, sim_fakeSeq,  brightness);
}

void SIM_SendFakeDGRPowerPacketToSelf_Next(const char *groupName, int powerBits, int powerCount) {
	
	sim_fakeSeq++;

	SIM_SendFakeDGRPowerPacketToSelf(groupName, sim_fakeSeq, powerBits, powerCount);
}

static void Test_DeviceGroups_StringBounds(void) {
	bitMessage_t msg;
	byte name[] = { 'r', 'o', 'o', 'm', 0, 42 };
	char out[5];
	byte longName[33];
	char groupName[32];

	MSG_BeginReading(&msg, name, sizeof(name));
	SELFTEST_ASSERT(MSG_ReadString(&msg, out, sizeof(out)) == 4);
	SELFTEST_ASSERT(!strcmp(out, "room"));
	SELFTEST_ASSERT(MSG_ReadByte(&msg) == 42);

	MSG_BeginReading(&msg, name, sizeof(name));
	SELFTEST_ASSERT(MSG_ReadString(&msg, out, sizeof(out) - 1) == -1);
	SELFTEST_ASSERT(msg.position == 0 && out[0] == 0);

	MSG_BeginReading(&msg, name, 4);
	SELFTEST_ASSERT(MSG_ReadString(&msg, out, sizeof(out)) == -1);
	SELFTEST_ASSERT(msg.position == 0 && out[0] == 0);

	memset(longName, 'a', sizeof(longName));
	longName[31] = 0;
	MSG_BeginReading(&msg, longName, 32);
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == 31);
	SELFTEST_ASSERT(groupName[31] == 0);
	longName[31] = 'a';
	longName[32] = 0;
	MSG_BeginReading(&msg, longName, sizeof(longName));
	SELFTEST_ASSERT(MSG_ReadString(&msg, groupName, sizeof(groupName)) == -1);
	SELFTEST_ASSERT(msg.position == 0 && groupName[0] == 0);
}

static void Test_DeviceGroups_FullPacket(const char *groupName) {
	byte packet[MAX_DGR_PACKET + 1];
	int len = DGR_Quick_FormatPowerState(packet, MAX_DGR_PACKET, groupName, ++sim_fakeSeq, 0, 2, 2);
	// Insert a length-prefixed command before the five-byte power item and EOL.
	int offset = len - 6;
	int commandLen = MAX_DGR_PACKET - len - 2;
	memmove(packet + MAX_DGR_PACKET - 6, packet + offset, 6);
	packet[offset] = DGR_ITEM_COMMAND;
	packet[offset + 1] = (byte)commandLen;
	memset(packet + offset + 2, 'x', commandLen);
	packet[MAX_DGR_PACKET - 7] = 0;
	packet[MAX_DGR_PACKET] = 42;

	DGR_SpoofNextDGRPacketSource("192.168.0.123");
	DGR_ProcessIncomingPacket((char*)packet, MAX_DGR_PACKET + 1);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	DGR_ProcessIncomingPacket((char*)packet, MAX_DGR_PACKET);
	SELFTEST_ASSERT_CHANNEL(2, 1);
	SELFTEST_ASSERT(packet[MAX_DGR_PACKET] == 42);
}

void Test_DeviceGroups_TwoRelays() {
	const char *testName = "win_dblR3l4yTst";
	// reset whole device
	SIM_ClearOBK(0);
	PIN_SetPinRoleForPinIndex(9, IOR_Relay);
	PIN_SetPinChannelForPinIndex(9, 1);

	PIN_SetPinRoleForPinIndex(10, IOR_Relay);
	PIN_SetPinChannelForPinIndex(10, 2);

	CMD_ExecuteCommand("setChannel 1 0", 0);
	CMD_ExecuteCommand("setChannel 2 0", 0);

	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT_CHANNEL(2, 0);

	CFG_DeviceGroups_SetName(testName);
	CFG_DeviceGroups_SetRecvFlags(0);
	CFG_DeviceGroups_SetSendFlags(0);
	CMD_ExecuteCommand("startDriver DGR", 0);

	// wrong dgr name
	SIM_SendFakeDGRPowerPacketToSelf_Next("test_smOth3rGrps", 0b10, 2);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	// not enabled in flags
	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b10, 2);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT_CHANNEL(2, 0);

	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CFG_DeviceGroups_SetSendFlags(0);

	// should work
	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b10, 2);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT_CHANNEL(2, 1);

	// should work
	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b11, 2);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	SELFTEST_ASSERT_CHANNEL(2, 1);

	// should work
	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b01, 2);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	// Exercise the full receive capacity as well as the normal short packets.
	Test_DeviceGroups_FullPacket(testName);
	// Colour items from a lamp must not write PWM values into relay channels.
	{
		byte packet[MAX_DGR_PACKET];
		int len = DGR_Quick_FormatCommand(packet, sizeof(packet), testName, 1, 0, "128=1 5=128 224=#FF00000000");
		CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER | DGR_SHARE_LIGHT_BRI | DGR_SHARE_LIGHT_COLOR);
		DGR_SpoofNextDGRPacketSource("192.168.0.145");
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, 1);
	}
}

void Test_DeviceGroups_RGB() {
	const char *testName = "win_RGByTst";
	SIM_ClearOBK(0);
	PIN_SetPinRoleForPinIndex(24, IOR_PWM);
	PIN_SetPinChannelForPinIndex(24, 1);

	PIN_SetPinRoleForPinIndex(26, IOR_PWM);
	PIN_SetPinChannelForPinIndex(26, 2);

	PIN_SetPinRoleForPinIndex(9, IOR_PWM);
	PIN_SetPinChannelForPinIndex(9, 3);

	CFG_DeviceGroups_SetName(testName);
	CFG_DeviceGroups_SetRecvFlags(0);
	CFG_DeviceGroups_SetSendFlags(0);
	CMD_ExecuteCommand("startDriver DGR", 0);


	CMD_ExecuteCommand("led_enableAll 1", 0);
	CMD_ExecuteCommand("led_dimmer 100", 0);
	CMD_ExecuteCommand("led_basecolor_rgb FF0000", 0);

	SELFTEST_ASSERT_CHANNEL(1, 100);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	SIM_SendFakeDGRPowerPacketToSelf_Next("test_smOth3rGrps", 0b0, 1);

	SELFTEST_ASSERT_CHANNEL(1, 100);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b0, 1);

	SELFTEST_ASSERT_CHANNEL(1, 100);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CFG_DeviceGroups_SetSendFlags(0);

	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b0, 1);

	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	SIM_SendFakeDGRPowerPacketToSelf_Next(testName, 0b1, 1);

	SELFTEST_ASSERT_CHANNEL(1, 100);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	SIM_SendFakeDGRBrightnessPacketToSelf_Next(testName, 127);

	SELFTEST_ASSERT_CHANNEL(1, 100);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER | DGR_SHARE_LIGHT_BRI);
	CFG_DeviceGroups_SetSendFlags(0);

	SIM_SendFakeDGRBrightnessPacketToSelf_Next(testName, 127);

	printf("R %i G %i B %i\n", CHANNEL_Get(1), CHANNEL_Get(2), CHANNEL_Get(3));

	SELFTEST_ASSERT_CHANNEL(1, 20);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	SIM_SendFakeDGRBrightnessPacketToSelf_Next(testName, 255);

	printf("R %i G %i B %i\n", CHANNEL_Get(1), CHANNEL_Get(2), CHANNEL_Get(3));

	SELFTEST_ASSERT_CHANNEL(1, 100);
	SELFTEST_ASSERT_CHANNEL(2, 0);
	SELFTEST_ASSERT_CHANNEL(3, 0);

	// An OFF snapshot must remain OFF even if dimmer changes normally turn the lamp on.
	{
		byte packet[MAX_DGR_PACKET];
		int len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), testName, 1, false,
			0, 1, DGR_SHARE_POWER | DGR_SHARE_LIGHT_BRI, 0, 128, 0, NULL);
		CFG_SetFlag(OBK_FLAG_LED_AUTOENABLE_ON_ANY_ACTION, true);
		DGR_SpoofNextDGRPacketSource("192.168.0.146");
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, 0);
		CFG_SetFlag(OBK_FLAG_LED_AUTOENABLE_ON_ANY_ACTION, false);
	}

}
static void Test_DeviceGroups_RelayOffset(void) {
	SIM_ClearOBK(0);
	PIN_SetPinRoleForPinIndex(8, IOR_Button);
	PIN_SetPinChannelForPinIndex(8, 0);
	PIN_SetPinRoleForPinIndex(9, IOR_Relay);
	PIN_SetPinChannelForPinIndex(9, 1);
	CFG_DeviceGroups_SetName("offset");
	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CMD_ExecuteCommand("startDriver DGR", 0);
	SIM_SendFakeDGRPowerPacketToSelf("offset", 1, 1, 1);
	SELFTEST_ASSERT_CHANNEL(0, 0);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	CMD_ExecuteCommand("stopDriver DGR", 0);

	// A button-only remote can still map its first button to channel zero.
	SIM_ClearOBK(0);
	PIN_SetPinRoleForPinIndex(8, IOR_Button);
	PIN_SetPinChannelForPinIndex(8, 0);
	CFG_DeviceGroups_SetName("remote");
	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CMD_ExecuteCommand("startDriver DGR", 0);
	SIM_SendFakeDGRPowerPacketToSelf("remote", 1, 1, 1);
	SELFTEST_ASSERT_CHANNEL(0, 1);
	CMD_ExecuteCommand("DevGroupTie 1", 0);
	SIM_SendFakeDGRPowerPacketToSelf("remote", 2, 0, 1);
	SELFTEST_ASSERT_CHANNEL(0, 0);
	CMD_ExecuteCommand("stopDriver DGR", 0);
}

static void Test_DeviceGroups_Storage(void) {
	byte buffer[64];
	int len;
	SIM_ClearOBK(0);
	CFG_DeviceGroups_SetName("storage");
	CMD_ExecuteCommand("startDriver DGR", 0);
	SELFTEST_ASSERT(DGR_AllocatedGroupsForTest() == 1);
	SELFTEST_ASSERT(CMD_ExecuteCommand("DevGroupName0 invalid", 0) == CMD_RES_BAD_ARGUMENT);
	SELFTEST_ASSERT(CMD_ExecuteCommand("DevGroupName5 invalid", 0) == CMD_RES_BAD_ARGUMENT);
	SELFTEST_ASSERT(CMD_ExecuteCommand("DevGroupName12 invalid", 0) == CMD_RES_BAD_ARGUMENT);
	SELFTEST_ASSERT(CMD_ExecuteCommand("DevGroupName4 room", 0) == CMD_RES_OK);
	SELFTEST_ASSERT(!strcmp(CFG_DeviceGroups_GetNameByIndex(3), "room"));
	SELFTEST_ASSERT(!strcmp(CFG_DeviceGroups_GetNameByIndex(0), "storage"));
	SELFTEST_ASSERT(DGR_AllocatedGroupsForTest() == 2);
	CMD_ExecuteCommand("DevGroupName4 0", 0);
	SELFTEST_ASSERT(DGR_AllocatedGroupsForTest() == 1);
	DGR_CommandSetValue(0, 5, 255);
	DGR_CommandSetValue(0, 64, 65535);
	DGR_CommandSetValue(0, 130, 0xFFFFFFFF);
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "storage", 1, 0, "5=@+1 64=@+1 130=@+1");
	SELFTEST_ASSERT(len >= 11);
	if (len >= 11) {
		static const byte tail[] = { 5, 0, 64, 0, 0, 130, 0, 0, 0, 0, 0 };
		SELFTEST_ASSERT(!memcmp(buffer + len - sizeof(tail), tail, sizeof(tail)));
	}
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "storage", 2, 0, "5=10 5=@+1");
	SELFTEST_ASSERT(len >= 3 && buffer[len - 2] == 11);
	DGR_CommandSetValue(0, 5, 42);
	SELFTEST_ASSERT(DGR_Quick_FormatCommand(buffer, sizeof(buffer), "storage", 2, 0, "5=100 junk") < 0);
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "storage", 2, 0, "5=@+1");
	SELFTEST_ASSERT(len >= 3 && buffer[len - 2] == 43);
	DGR_AddToSendQueue(buffer, 3);
	CMD_ExecuteCommand("stopDriver DGR", 0);
	SELFTEST_ASSERT(DGR_AllocatedGroupsForTest() == 0);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	CMD_ExecuteCommand("startDriver DGR", 0);
	len = DGR_Quick_FormatCommand(buffer, sizeof(buffer), "storage", 2, 0, "5=@+1");
	SELFTEST_ASSERT(len >= 3 && buffer[len - 2] == 1);
	CMD_ExecuteCommand("stopDriver DGR", 0);
}

static void Test_DeviceGroups_Reconfigure(void) {
	SIM_ClearOBK(0);
	PIN_SetPinRoleForPinIndex(9, IOR_Relay);
	PIN_SetPinChannelForPinIndex(9, 1);
	CFG_DeviceGroups_SetSendFlags(DGR_SHARE_LIGHT_SCHEME);
	Test_FakeHTTPClientPacket_GET("cfg_dgr?name=first&name2=&name3=&name4=&r_pwr=1&s_pwr=1&bSet=1");
	SELFTEST_ASSERT(DRV_IsRunning("DGR"));
	SELFTEST_ASSERT(CFG_DeviceGroups_GetSendFlags() == (DGR_SHARE_LIGHT_SCHEME | DGR_SHARE_POWER));
	CMD_ExecuteCommand("DevGroupName2 other", 0);
	SIM_SendFakeDGRPowerPacketToSelf("first", 100, 1, 1);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	Test_FakeHTTPClientPacket_GET("cfg_dgr?name=second&name2=&name3=&name4=&r_pwr=1&bSet=1");
	SELFTEST_ASSERT(CFG_DeviceGroups_GetCount() == 1);
	SIM_SendFakeDGRPowerPacketToSelf("second", 0, 0, 1);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	// A repeat of sequence zero must not reapply the same command.
	CHANNEL_Set(1, 1, 0);
	SIM_SendFakeDGRPowerPacketToSelf("second", 0, 0, 1);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	SIM_SendFakeDGRPowerPacketToSelf("second", 1, 0, 1);
	SELFTEST_ASSERT_CHANNEL(1, 0);

	DGR_FlushSendQueue();
	CMD_ExecuteCommand("DGR_SendPower second 0 1", 0);
	CMD_ExecuteCommand("DGR_SendPower second 1 1", 0);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 2);
	// 11-byte prefix, group and NUL, sequence and flags, power item.
	SELFTEST_ASSERT(DGR_GetPendingPacketByteForTest(1, strlen(TASMOTA_DEVICEGROUPS_HEADER "second") + 6) == 1);
	CMD_ExecuteCommand("DevGroupName third", 0);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	CMD_ExecuteCommand("DGR_SendPower third 1 1", 0);
	CMD_ExecuteCommand("DevGroupTie 1", 0);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	CMD_ExecuteCommand("stopDriver DGR", 0);
}

void DGR_RunRetryForTest(uint32_t deadline, uint32_t now);
static int DGR_TestPacketSequence(int packet, const char *name) {
	int offset = strlen(TASMOTA_DEVICEGROUPS_HEADER) + strlen(name) + 1;
	return DGR_GetPendingPacketByteForTest(packet, offset)
		+ 256 * DGR_GetPendingPacketByteForTest(packet, offset + 1);
}

static void DGR_TestRetryState(void) {
	byte ack[64];
	int len;
	SIM_ClearOBK(0);
	CFG_DeviceGroups_SetName("retry");
	CMD_ExecuteCommand("startDriver DGR", 0);
	DGR_SpoofNextDGRPacketSource("192.168.0.130");
	len = DGR_Quick_FormatACK(ack, sizeof(ack), "retry", 0);
	DGR_ProcessIncomingPacket((char *)ack, len);
	SELFTEST_ASSERT(CMD_ExecuteCommand("DevGroupSend 128=1", 0) == CMD_RES_OK);
	DGR_FlushSendQueue();
	// A valid deadline can wrap to zero.
	DGR_RunRetryForTest(0, 0);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 1);
	CMD_ExecuteCommand("DGR_SendPower retry 0 1", 0);
	len = DGR_Quick_FormatACK(ack, sizeof(ack), "retry", DGR_TestPacketSequence(1, "retry"));
	DGR_ProcessIncomingPacket((char *)ack, len);
	DGR_RunRetryForTest(1, 45001);
	SELFTEST_ASSERT(DGR_GetMemberCountForTest() == 1);
	CMD_ExecuteCommand("stopDriver DGR", 0);
}

void DGR_SetDiscoveringForTest(bool discovering);
void DGR_RunRepliesForTest(uint32_t elapsed);
bool DGR_FirstPacketTargetsForTest(const char *ip);

static void Test_DeviceGroups_RelayRetry(void) {
	byte packet[MAX_DGR_PACKET];
	int len, pass, sequence, previous = 0;
	const char *name = "restart";
	const char *peer = "192.168.0.115";
	SIM_ClearOBK(0);
	CFG_DeviceGroups_SetName(name);
	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CFG_DeviceGroups_SetSendFlags(DGR_SHARE_POWER);
	for (pass = 0; pass < 2; pass++) {
		CMD_ExecuteCommand("startDriver DGR", 0);
		CMD_ExecuteCommand("DevGroupTie 1", 0);
		DGR_SetDiscoveringForTest(false);
		DGR_FlushSendQueue();
		DGR_SpoofNextDGRPacketSource(peer);
		len = DGR_Quick_FormatACK(packet, sizeof(packet), name, 0);
		DGR_ProcessIncomingPacket((char *)packet, len);
		CHANNEL_Set(1, 1, 0);
		SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 1);
		sequence = DGR_TestPacketSequence(0, name);
		SELFTEST_ASSERT(sequence > 0 && (!pass || DGR_IsSequenceNewerForTest(sequence, previous)));
		previous = sequence;
		DGR_FlushSendQueue();

		// The missing peer still needs ON until a different sender changes it.
		DGR_SpoofNextDGRPacketSource("192.168.0.116");
		len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, 10, 0, 1, 1);
		DGR_ProcessIncomingPacket((char *)packet, len);
		DGR_FlushSendQueue();
		DGR_RunRetryForTest(3000, 3000);
		SELFTEST_ASSERT(DGR_FirstPacketTargetsForTest(peer));
		SELFTEST_ASSERT(DGR_TestPacketSequence(0, name) == sequence);
		DGR_FlushSendQueue();
		len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, 11, 0, 0, 1);
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, 0);
		DGR_FlushSendQueue();
		DGR_RunRetryForTest(6200, 6200);
		SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
		CMD_ExecuteCommand("stopDriver DGR", 0);
	}
}

static void Test_DeviceGroups_DiscoveryCollision(void) {
	byte packet[MAX_DGR_PACKET];
	int len;
	int power;
	const char *name = "join";
	const char *peer = "192.168.0.110";
	SIM_ClearOBK(0);
	CFG_DeviceGroups_SetName(name);
	CFG_DeviceGroups_SetRecvFlags(DGR_SHARE_POWER);
	CFG_DeviceGroups_SetSendFlags(DGR_SHARE_POWER);
	CMD_ExecuteCommand("startDriver DGR", 0);
	CMD_ExecuteCommand("DevGroupTie 1", 0);
	DGR_SetDiscoveringForTest(false);
	DGR_FlushSendQueue();

	// An established member must answer only the requester, without replacing
	// an outstanding live update with its reply.
	SELFTEST_ASSERT(CMD_ExecuteCommand("DevGroupSend 128=1", 0) == CMD_RES_OK);
	DGR_FlushSendQueue();
	DGR_SpoofNextDGRPacketSource(peer);
	len = DGR_Quick_FormatStatusRequestWithFlags(packet, sizeof(packet), name, 1,
		DGR_FLAG_RESET | DGR_FLAG_STATUS_REQUEST);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 1); // ACK only
	DGR_FlushSendQueue();
	DGR_RunRepliesForTest(DGR_RELAY_REPLY_DELAY - 1);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	DGR_RunRepliesForTest(DGR_RELAY_REPLY_DELAY);
	SELFTEST_ASSERT(DGR_FirstPacketTargetsForTest(peer));
	SELFTEST_ASSERT(DGR_GetPendingPacketByteForTest(0, strlen(TASMOTA_DEVICEGROUPS_HEADER "join") + 3)
		== (DGR_FLAG_FULL_STATUS | DGR_FLAG_DIRECT));
	DGR_FlushSendQueue();
	DGR_RunRetryForTest(1, 2);
	SELFTEST_ASSERT(DGR_GetPendingPacketByteForTest(0, strlen(TASMOTA_DEVICEGROUPS_HEADER "join") + 3) == 0);
	DGR_FlushSendQueue();

	// Native Tasmota replies to another member's probe with a multicast FULL.
	// A local switch wins during that exchange, not indefinitely.
	DGR_ProcessIncomingPacket((char *)packet, len);
	DGR_FlushSendQueue();
	CHANNEL_Set(1, 0, 0);
	DGR_SpoofNextDGRPacketSource("192.168.0.116");
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 19, false,
		1, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	DGR_FlushSendQueue();
	// Lose the multicast and first retry. A newer direct ACK would
	// retire the second retry without delivering the live OFF.
	DGR_RunRetryForTest(1, 2);
	SELFTEST_ASSERT(DGR_FirstPacketTargetsForTest(peer));
	DGR_FlushSendQueue();
	DGR_RunRepliesForTest(DGR_RELAY_REPLY_DELAY);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	DGR_RunRetryForTest(2, 3);
	SELFTEST_ASSERT(DGR_FirstPacketTargetsForTest(peer));
	SELFTEST_ASSERT(DGR_GetPendingPacketByteForTest(0, strlen(TASMOTA_DEVICEGROUPS_HEADER "join") + 3) == 0);
	DGR_FlushSendQueue();
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 20, false,
		1, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	DGR_FlushSendQueue();

	// A direct reply can overtake the sender's live packet. Ignore the
	// conflicting snapshot, but still accept the live change exactly once.
	DGR_SetDiscoveringForTest(true);
	DGR_SpoofNextDGRPacketSource("192.168.0.114");
	len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, 338, 0, 1, 1);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	DGR_SpoofNextDGRPacketSource("192.168.0.115");
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 366, true,
		0, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, 365, 0, 0, 1);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, 365, 0, 1, 1);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	DGR_FlushSendQueue();

	// A joining member needs the initial snapshot, then a live change wins
	// over another peer's older snapshot regardless of its sequence number.
	for (power = 0; power <= 1; power++) {
		int seq = 194 + power * 3;
		CHANNEL_Set(1, power, 0);
		DGR_SetDiscoveringForTest(true);
		DGR_SpoofNextDGRPacketSource("192.168.0.111");
		len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, seq, false,
			!power, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, !power);
		len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, seq + 1, 0, power, 1);
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, power);
		DGR_SpoofNextDGRPacketSource("192.168.0.112");
		len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 190 + power * 3, true,
			!power, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, power);
		len = DGR_Quick_FormatPowerState(packet, sizeof(packet), name, 191 + power * 3, 0, !power, 1);
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, !power);
		// This peer just sent the live change. A newer status from it can
		// include the next change after queue recovery.
		len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 192 + power * 3, false,
			power, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
		DGR_ProcessIncomingPacket((char *)packet, len);
		SELFTEST_ASSERT_CHANNEL(1, power);
		DGR_FlushSendQueue();
	}
	// Joining an established group must not publish its old state back to it.
	DGR_SetDiscoveringForTest(false);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 0);
	// A delayed reply is not a new group command.
	DGR_SpoofNextDGRPacketSource("192.168.0.111");
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 199, true,
		0, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	// Outside discovery an explicit full status still resynchronises power.
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 200, false,
		0, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	// A local switch after receiving a snapshot is a new command.
	DGR_SetDiscoveringForTest(true);
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 201, true,
		0, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	DGR_FlushSendQueue();
	// A second peer must not undo the first reply before the local
	// change reaches the send callback.
	DGR_SpoofNextDGRPacketSource("192.168.0.117");
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 308, true,
		1, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	DGR_FlushSendQueue();
	CHANNEL_Set(1, 1, 0);
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 309, true,
		0, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 1);
	DGR_FlushSendQueue();

	// No peer has replied yet, but the first RESET is already on the wire.
	DGR_SetDiscoveringForTest(true);
	DGR_FlushSendQueue();
	CHANNEL_Set(1, 0, 0);
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 310, true,
		1, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	SELFTEST_ASSERT(DGR_GetPendingPacketCountForTest() == 1);
	SELFTEST_ASSERT(DGR_GetPendingPacketByteForTest(0, strlen(TASMOTA_DEVICEGROUPS_HEADER "join") + 3) == 0);
	// A native peer can still multicast a FULL reply to our own RESET.
	DGR_SpoofNextDGRPacketSource("192.168.0.116");
	len = DGR_Quick_FormatFullStatus(packet, sizeof(packet), name, 21, false,
		1, 1, DGR_SHARE_POWER, 0, 0, 0, NULL);
	DGR_ProcessIncomingPacket((char *)packet, len);
	SELFTEST_ASSERT_CHANNEL(1, 0);
	CMD_ExecuteCommand("stopDriver DGR", 0);
}

void Test_DeviceGroups() {
	Test_DeviceGroups_DiscoveryCollision();
	DGR_TestRetryState();
	Test_DeviceGroups_RelayRetry();
	Test_DeviceGroups_Reconfigure();
	Test_DeviceGroups_StringBounds();
	Test_DeviceGroups_TruncatedItems();
	Test_DeviceGroups_FullStatusFormat();
	Test_DeviceGroups_HeaderOnlyMessages();
	Test_DeviceGroups_CommandFormatAndExtendedItems();
	Test_DeviceGroups_NoShareItemFlag();
	Test_DeviceGroups_CommandStateIsPerGroup();
	Test_DeviceGroups_MultipleGroupsAndTies();
	Test_DeviceGroups_ACKGroupFiltering();
	Test_DeviceGroups_WrapSafeTimer();
	Test_DeviceGroups_WrapSafeSequence();

	Test_DeviceGroups_TwoRelays();
	Test_DeviceGroups_RGB();
	Test_DeviceGroups_QueueSaturation();
	Test_DeviceGroups_RelayOffset();
	Test_DeviceGroups_Storage();

}


#endif
