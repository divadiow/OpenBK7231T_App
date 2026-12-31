
void HAL_RebootModule();
void HAL_Delay_us(int delay);
void HAL_Configure_WDT();
void HAL_Run_WDT();
void HAL_RegisterPlatformSpecificCommands();
#if PLATFORM_RDA5981_ALT
int RDA_ScheduleDeepSleep(unsigned int seconds, int pin);
int HAL_RDA5981_FindWakePin(int requested);
int HAL_RDA5981_SetWakeEdge(int pin, int edge);
void HAL_RDA5981_DeepSleep(unsigned int seconds, int pin);
#endif
#if PLATFORM_ECR6600
int HAL_ECR6600_ScheduleDeepSleep(unsigned int sleepSeconds);
#endif
