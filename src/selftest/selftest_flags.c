#ifdef WINDOWS

#include "selftest_local.h"

void Test_Flags() {
	// reset whole device
	SIM_ClearOBK(0);
	// test flags
	// 2^6 = 64
	CMD_ExecuteCommand("flags 64", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = i == 6;
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// 2^31 = 2147483648
	CMD_ExecuteCommand("flags 2147483648", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = i == 31;
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// 2^32 = 4294967296
	CMD_ExecuteCommand("flags 4294967296", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = i == 32;
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// 2^33 = 4294967296
	CMD_ExecuteCommand("flags 8589934592", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = i == 33;
		SELFTEST_ASSERT_FLAG(i, bSet);
	}

	// 2^33+2^1+2^0 = 8589934595
	CMD_ExecuteCommand("flags 8589934595", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = (i == 33 || i == 0 || i == 1);
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// append flag 55
	CMD_ExecuteCommand("SetFlag 55 1", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = (i == 33 || i == 0 || i == 1 || i == 55);
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// append flag 63
	CMD_ExecuteCommand("SetFlag 63 1", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = (i == 33 || i == 0 || i == 1 || i == 55 || i == 63);
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// clear flag 55
	CMD_ExecuteCommand("SetFlag 55 0", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = (i == 33 || i == 0 || i == 1 || i == 63);
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// zero
	CMD_ExecuteCommand("flags 0", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = false;
		SELFTEST_ASSERT_FLAG(i, bSet);
	}
	// test for bug from:
	// https://www.elektroda.com/rtvforum/viewtopic.php?p=20932845#20932845
	CMD_ExecuteCommand("flags 1156  ", 0);
	for (int i = 0; i < 64; i++) {
		bool bSet = false;
		// 2, 7 and 10
		// 2^2+2^7+2^10=1156
		if (i == 2 || i == 7 || i == 10) {
			bSet = true;
		}
		SELFTEST_ASSERT_FLAG(i, bSet);
	}

	// HTTP exports must preserve both words and stay unsigned, including bit 63.
	const struct {
		uint32_t low;
		uint32_t high;
		const char *decimal;
	} httpFlags[] = {
		{ 0, 0, "0" },
		{ 0x80000000u, 0, "2147483648" },
		{ 0, 1, "4294967296" },
		{ 3, 2, "8589934595" },
		{ 1, 0x200000u, "9007199254740993" },
		{ 0, 0x80000000u, "9223372036854775808" },
		{ 0xFFFFFFFFu, 0xFFFFFFFFu, "18446744073709551615" },
	};
	for (int i = 0; i < sizeof(httpFlags) / sizeof(httpFlags[0]); i++) {
		CFG_SetFlags(httpFlags[i].low, httpFlags[i].high);
		Test_FakeHTTPClientPacket_JSON("api/info");
		SELFTEST_ASSERT_JSON_VALUE_STRING(0, "flags", httpFlags[i].decimal);
		Test_FakeHTTPClientPacket_JSON("cm?cmnd=Flags");
		SELFTEST_ASSERT_JSON_VALUE_STRING(0, "Flags", httpFlags[i].decimal);
	}
	CFG_SetFlags(0, 0);
}


#endif
