/* Private to new_mqtt.c, serialized by the lwIP core. The pinned SDK
 * reports SUBACK 0x80 as ERR_ABRT and removes timed-out requests. Tokens
 * are opaque values, never pointers to mutable per-connection storage. */
#include <stdint.h>
static struct {
    uintptr_t generation;
    unsigned pending, accepted, required;
    unsigned char retry, delay;
    bool active, ready;
} opl_session;

static void opl_session_end(void)
{
    uintptr_t next = opl_session.generation + 16;
    memset(&opl_session, 0, sizeof(opl_session));
    opl_session.generation = next ? next : 16;
    g_just_connected = 0;
}

static void opl_session_ack(void *token, err_t result)
{
    uintptr_t id = (uintptr_t)token;
    unsigned index = id & 15;
    unsigned bit = 1u << index;
    if ((id & ~(uintptr_t)15) != opl_session.generation ||
        !(opl_session.pending & bit)) return;
    opl_session.pending &= ~bit;
    if (result != ERR_OK) {
        /* Optional telemetry and HA birth topics cannot disable local control.
         * Retry them on the next connection. */
        if (index < OPL_ROUTE_COUNT && !(opl_session.required & bit)) {
            opl_session.accepted |= bit;
            return;
        }
        if (!opl_session.delay) {
            opl_session.delay = 1u << opl_session.retry;
            if (opl_session.retry < 5) opl_session.retry++;
        }
        return;
    }
    opl_session.accepted |= bit;
    if (index == OPL_ROUTE_COUNT) {
        opl_session.ready = true;
        g_just_connected = 1;
    }
}

static void opl_session_tick(mqtt_client_t *client)
{
    if (!opl_session.active || opl_session.ready) return;
    if (opl_session.delay && --opl_session.delay) return;
    for (unsigned i = 0; i <= OPL_ROUTE_COUNT; i++) {
        unsigned bit = 1u << i;
        if ((opl_session.pending | opl_session.accepted) & bit) continue;
        void *token = (void *)(opl_session.generation | i);
        err_t err;
        if (i < OPL_ROUTE_COUNT) {
            if (i >= (unsigned)numCallbacks || !callbacks[i]) continue;
            opl_session.pending |= bit;
            err = mqtt_sub_unsub(client, callbacks[i]->subscriptionTopic, 1,
                                 opl_session_ack, token, 1);
        } else {
            if (!opl_session.required ||
                (opl_session.accepted & opl_session.required) != opl_session.required) return;
            char topic[CGF_MQTT_CLIENT_ID_SIZE + 16];
            snprintf(topic, sizeof(topic), "%s/connected", CFG_GetMQTTClientId());
            opl_session.pending |= bit;
            err = mqtt_publish(client, topic, "online", 6, 2, true, opl_session_ack, token);
        }
        if (err != ERR_OK) opl_session_ack(token, err);
    }
}

static void opl_session_begin(mqtt_client_t *client)
{
    opl_session_end();
    opl_session.active = true;
    /* IDs 1..5 are client/group set, cmnd and client get. */
    for (int i = 0; i < 5; i++)
        if (callbacks[i]) opl_session.required |= 1u << i;
    opl_session_tick(client);
}
