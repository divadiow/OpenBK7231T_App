#include <assert.h>
#include <string.h>
#define CGF_MQTT_CLIENT_ID_SIZE 64
typedef int (*mqtt_callback_fn)(void *);
typedef struct { char *topic, *subscriptionTopic; int ID; mqtt_callback_fn callback; } mqtt_callback_t;
static mqtt_callback_t *callbacks[32];
static int numCallbacks;
#include "../mqtt_routes.h"
static int noop(void *arg) { return arg != NULL; }
int main(void)
{
    mqtt_callback_fn matched[OPL_ROUTE_COUNT];
    char large[81];
    memset(large, 'a', 80);
    large[80] = 0;
    for (int cycle = 0; cycle < 10000; cycle++) {
        MQTT_ClearCallbacks();
        assert(!opl_matching_routes("dev/1/set", matched));
        for (int i = 1; i <= 8; i++)
            assert(!MQTT_RegisterCallback("dev/", "dev/+/set", i, noop));
        assert(MQTT_RegisterCallback(large, "sub", 4, noop) < 0);
        assert(MQTT_RegisterCallback("dev/", "sub", 9, noop) < 0);
        assert(opl_matching_routes("dev/1/set", matched) == 8);
        assert(!opl_matching_routes("other/1/set", matched));
        assert(MQTT_RemoveCallback(1) == 1);
        assert(MQTT_RemoveCallback(1) == 0);
        assert(opl_matching_routes("dev/1/set", matched) == 7);
        assert(matched[0] == noop);
    }
    MQTT_ClearCallbacks();
    char filter[] = "dev/+/set";
    assert(!MQTT_RegisterCallback("dev/", filter, 1, noop));
    filter[0]='x';
    assert(!strcmp(callbacks[0]->subscriptionTopic, "dev/+/set"));
    assert(!MQTT_RegisterCallback("dev2/", "dev2/+/set", 2, noop));
    assert(opl_matching_routes("dev2/1/set", matched) == 1);
    assert(!opl_matching_routes("dev20/1/set", matched));
    assert(MQTT_RegisterCallback("dev/", "other/+", 1, noop) < 0);
    assert(opl_matching_routes("dev/2/set", matched) == 1);
    return 0;
}
