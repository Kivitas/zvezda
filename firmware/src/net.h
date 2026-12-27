/* Wi-Fi station + MQTT client. Credentials come from NVS, else menuconfig. */
#ifndef ZV_NET_H
#define ZV_NET_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "zv_app.h"

/* Called from the MQTT task for every telecommand; must not block. */
typedef void (*net_tc_cb_t)(const uint8_t *data, size_t len, uint64_t t_rx_us);

void net_start(net_tc_cb_t on_tc);
/* Queue a packet for publishing. Never blocks; single producer (the supervisor task). */
void net_publish(zv_topic_t topic, const uint8_t *data, size_t len, bool reliable);
bool net_connected(void);
int8_t net_rssi(void);

#endif
