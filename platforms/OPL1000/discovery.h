/* Included only by the OPL1000 HTTP translation unit. One retained
 * announcement per tick. A new request supersedes any previous scan. */
static bool discoverySent;
static char discoveryPrefix[32];
static unsigned discoveryNext = CHANNEL_MAX, discoveryGeneration;

static bool discoveryName(const char *s) {
    if (!s || !*s) return false;
    for (; *s; ++s)
        if (!( (*s >= '0' && *s <= '9') || (*s >= 'A' && *s <= 'Z') ||
               (*s >= 'a' && *s <= 'z') || *s == '_' || *s == '-' || *s == '.'))
            return false;
    return true;
}

static bool discoveryStart(const char *prefix) {
    if (!prefix || !*prefix) prefix = "homeassistant";
    if (strlen(prefix) >= sizeof(discoveryPrefix) || !discoveryName(prefix) ||
        !OPL_BeginEdit()) return false;
    bool valid = discoveryName(CFG_GetMQTTClientId());
    if (valid) {
        strcpy(discoveryPrefix, prefix);
        discoveryNext = 0;
        discoverySent = false;
        ++discoveryGeneration;
    }
    OPL_EndEdit();
    return valid;
}

void doHomeAssistantDiscovery(const char *topic, http_request_t *request) {
    (void)request;
    discoveryStart(topic);
}

__attribute__((noinline)) void OPL_DiscoveryTick(void) {
    char topic[144], json[384];
    if (!MQTT_IsReady() || !OPL_BeginEdit()) return;
    for (; discoveryNext < CHANNEL_MAX; ++discoveryNext) {
        unsigned ch = discoveryNext;
        if (CHANNEL_HasNeverPublishFlag(ch)) continue;
        bool relay = h_isChannelRelay(ch);
        bool pwm = !relay && h_isChannelPWM(ch);
        if (!relay && !pwm && !h_isChannelDigitalInput(ch)) continue;
        const char *id = CFG_GetMQTTClientId();
        const char *kind = relay ? "switch" : pwm ? "number" : "binary_sensor";
        if (!discoveryName(id)) break;
        int n = snprintf(topic, sizeof(topic), "%s/%s/%s_%u/config", discoveryPrefix, kind, id, ch);
        if (n < 0 || n >= (int)sizeof(topic)) break;
        char command[40] = "";
        if (relay || pwm) snprintf(command, sizeof(command), "\"cmd_t\":\"~/%u/set\",", ch);
        n = snprintf(json, sizeof(json),
            "{\"~\":\"%s\",\"name\":\"%s %u\",\"uniq_id\":\"%s_%u\","
            "\"avty_t\":\"~/connected\",\"stat_t\":\"~/%u%s\",%s%s}",
            id, kind, ch, id, ch, ch, CFG_HasFlag(OBK_FLAG_MQTT_NEVERAPPENDGET) ? "" : "/get",
            command, pwm ? "\"min\":0,\"max\":100,\"step\":1" : "\"pl_on\":\"1\",\"pl_off\":\"0\"");
        if (n < 0 || n >= (int)sizeof(json)) break;
        unsigned generation = discoveryGeneration;
        OPL_EndEdit();
        if (MQTT_Publish("", topic, json, OBK_PUBLISH_FLAG_RAW_TOPIC_NAME |
                         OBK_PUBLISH_FLAG_RETAIN) == OBK_PUBLISH_OK && OPL_BeginEdit()) {
            if (generation == discoveryGeneration) {
                discoveryNext++;
                discoverySent = true;
            }
            OPL_EndEdit();
        }
        return;
    }
    discoveryNext = CHANNEL_MAX;
    bool refresh = discoverySent;
    discoverySent = false;
    OPL_EndEdit();
    if (refresh) MQTT_PublishOnlyDeviceChannelsIfPossible();
}
