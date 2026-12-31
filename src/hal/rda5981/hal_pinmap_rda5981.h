#if defined(PLATFORM_RDA5981) || defined(PLATFORM_RDA5981_ALT)


#include "../../new_common.h"
#include "../../logging/logging.h"
#include "../../new_cfg.h"
#include "../../new_pins.h"
#include <gpio_api.h>
#include "pwmout_api.h"
#ifdef PLATFORM_RDA5981
#include "gpio_irq_api.h"
#else
#define gpio_irq_t gpio_t
#endif

typedef struct rdaPinMapping_s
{
	const char* name;
	PinName pin;
	gpio_t* gpio;
	gpio_irq_t* irq;
	pwmout_t* pwm;
} rdaPinMapping_t;

extern rdaPinMapping_t g_pins[];
extern int g_numPins;

#endif // PLATFORM_RDA5981
