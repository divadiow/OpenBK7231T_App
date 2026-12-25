/* Included only by the OPL1000 HTTP translation unit. One retained
 * announcement per tick. A new request supersedes any previous scan. */
static bool discoverySent, discoveryRetiring;
static char discoveryPrefix[32], discoveryPreviousPrefix[32];
static char discoveryTargetClient[CGF_MQTT_CLIENT_ID_SIZE];
static char discoveryPreviousClient[CGF_MQTT_CLIENT_ID_SIZE];
/* Track only entities this boot has announced; never clear a broad prefix. */
static unsigned char discoveryKinds[CHANNEL_MAX];
static unsigned discoveryNext = CHANNEL_MAX, discoveryGeneration;

static const char *discoveryKindName(unsigned kind) {
    static const char *const names[] = {"", "switch", "number", "binary_sensor"};
    return kind < sizeof(names) / sizeof(names[0]) ? names[kind] : "";
}

static unsigned discoveryChannelKind(unsigned channel) {
    if (h_isChannelRelay(channel)) return 1;
    if (h_isChannelPWM(channel)) return 2;
    if (h_isChannelDigitalInput(channel)) return 3;
    return 0;
}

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
    const char *id = CFG_GetMQTTClientId();
    bool valid = discoveryName(id) && strlen(id) < sizeof(discoveryTargetClient);
    if (valid) {
        strcpy(discoveryPrefix, prefix);
        strcpy(discoveryTargetClient, id);
        discoveryNext = 0;
        discoverySent = false;
        discoveryRetiring = true;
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
    for (;;) {
        if (discoveryNext >= CHANNEL_MAX) {
            if (discoveryRetiring) {
                strcpy(discoveryPreviousClient, discoveryTargetClient);
                strcpy(discoveryPreviousPrefix, discoveryPrefix);
                discoveryRetiring = false;
                discoveryNext = 0;
            } else {
                bool refresh = discoverySent;
                discoverySent = false;
                OPL_EndEdit();
                if (refresh) MQTT_PublishOnlyDeviceChannelsIfPossible();
                return;
            }
        }
        unsigned ch = discoveryNext;
        unsigned kind = CHANNEL_HasNeverPublishFlag(ch) ? 0 : discoveryChannelKind(ch);
        const char *id = CFG_GetMQTTClientId();
        if (!discoveryName(id) || strcmp(id, discoveryTargetClient)) {
            discoveryRetiring = discoverySent = false;
            discoveryNext = CHANNEL_MAX;
            break;
        }
        if (discoveryRetiring) {
            unsigned previous = discoveryKinds[ch];
            bool renamed = strcmp(discoveryPreviousClient, discoveryTargetClient) != 0 ||
                           strcmp(discoveryPreviousPrefix, discoveryPrefix) != 0;
            if (!previous || (!renamed && previous == kind)) {
                discoveryNext++;
                continue;
            }
            int n = snprintf(topic, sizeof(topic), "%s/%s/%s_%u/config",
                             discoveryPreviousPrefix, discoveryKindName(previous),
                             discoveryPreviousClient, ch);
            if (n < 0 || n >= (int)sizeof(topic)) break;
            unsigned generation = discoveryGeneration;
            OPL_EndEdit();
            if (MQTT_Publish("", topic, "", OBK_PUBLISH_FLAG_RAW_TOPIC_NAME |
                             OBK_PUBLISH_FLAG_RETAIN) == OBK_PUBLISH_OK) {
                // Only this tick writes the ledger. A concurrent scan request
                // replaces the cursor, never the facts about queued topics.
                discoveryKinds[ch] = 0;
                if (!OPL_BeginEdit()) return;
                if (generation == discoveryGeneration) {
                    discoveryNext++;
                }
                OPL_EndEdit();
            }
            return;
        }
        if (!kind) {
            discoveryNext++;
            continue;
        }
        const char *kindName = discoveryKindName(kind);
        int n = snprintf(topic, sizeof(topic), "%s/%s/%s_%u/config", discoveryPrefix, kindName, id, ch);
        if (n < 0 || n >= (int)sizeof(topic)) break;
        char command[40] = "";
        if (kind == 1 || kind == 2) snprintf(command, sizeof(command), "\"cmd_t\":\"~/%u/set\",", ch);
        n = snprintf(json, sizeof(json),
            "{\"~\":\"%s\",\"name\":\"%s %u\",\"uniq_id\":\"%s_%u\","
            "\"avty_t\":\"~/connected\",\"stat_t\":\"~/%u%s\",%s%s}",
            id, kindName, ch, id, ch, ch, CFG_HasFlag(OBK_FLAG_MQTT_NEVERAPPENDGET) ? "" : "/get",
            command, kind == 2 ? "\"min\":0,\"max\":100,\"step\":1" : "\"pl_on\":\"1\",\"pl_off\":\"0\"");
        if (n < 0 || n >= (int)sizeof(json)) break;
        unsigned generation = discoveryGeneration;
        OPL_EndEdit();
        if (MQTT_Publish("", topic, json, OBK_PUBLISH_FLAG_RAW_TOPIC_NAME |
                         OBK_PUBLISH_FLAG_RETAIN) == OBK_PUBLISH_OK) {
            discoveryKinds[ch] = kind;
            if (!OPL_BeginEdit()) return;
            if (generation == discoveryGeneration) {
                discoveryNext++;
                discoverySent = true;
            }
            OPL_EndEdit();
        }
        return;
    }
    OPL_EndEdit();
}
