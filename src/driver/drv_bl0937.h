#pragma once

void BL0937_Init(void);
void BL0937_RunEverySecond(void);

#if PLATFORM_W800
void BL0937_W800_Stop(void);
#endif
