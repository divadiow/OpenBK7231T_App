/* Private to new_mqtt.c. Callers serialize changes with the lwIP core. */
#define OPL_ROUTE_COUNT 8
static struct {
    mqtt_callback_t route;
    unsigned char prefix;
    char sub[CGF_MQTT_CLIENT_ID_SIZE + 16];
} slots[OPL_ROUTE_COUNT];

void MQTT_ClearCallbacks(void)
{
    memset(callbacks, 0, sizeof(callbacks));
    numCallbacks = 0;
}

int MQTT_RegisterCallback(const char *base, const char *sub, int id, mqtt_callback_fn fn)
{
    if (!base || !sub || !fn || id < 1 || id > OPL_ROUTE_COUNT) return -1;
    int i = id - 1;
    size_t n = strlen(base);
    /* Every built-in route subscribes to base + a one-level wildcard.
     * Store only the subscription and compare its stable prefix. */
    if (!n || n >= sizeof(slots[i].sub) || strlen(sub) >= sizeof(slots[i].sub) ||
        strncmp(sub, base, n) || sub[n] != '+')
        return -3;
    slots[i].prefix = (unsigned char)n;
    strcpy(slots[i].sub, sub);
    slots[i].route = (mqtt_callback_t){slots[i].sub, slots[i].sub, id, fn};
    callbacks[i] = &slots[i].route;
    if (numCallbacks < id) numCallbacks = id;
    return 0;
}

int MQTT_RemoveCallback(int id)
{
    if (id < 1 || id > numCallbacks || !callbacks[id-1]) return 0;
    callbacks[id-1] = NULL;
    return 1;
}

static int opl_matching_routes(const char *topic, mqtt_callback_fn *out)
{
    int n = 0;
    for (int i = 0; i < numCallbacks; ++i) {
        mqtt_callback_t *r = callbacks[i];
        if (r && !strncmp(topic, r->topic, slots[i].prefix)) out[n++] = r->callback;
    }
    return n;
}
