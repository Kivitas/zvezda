/*
 * Node application core: supervisor wiring, telemetry and telecommands. Portable C99,
 * no OS or hardware calls, so the same code runs on the ESP32 and in host tests.
 * NOT thread-safe: all calls must come from one task (the supervisor task).
 */
#ifndef ZV_APP_H
#define ZV_APP_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "zv_hw_config.h"
#include "zv_supervisor.h"

#define ZV_APP_SUP_MEM 8192u
#define ZV_APP_TX_MAX 768u
#define ZV_APP_TC_MAX 512u
#define ZV_APP_DEDUP 16u
#define ZV_APP_FRESH_US 3000000u /* heater needs a probe reading this recent */

typedef enum { ZV_TOPIC_TM, ZV_TOPIC_TC_ACK, ZV_TOPIC_SYNC } zv_topic_t;

typedef struct {
  /* reliable = event/mode/load/report (MQTT QoS 1); otherwise periodic data (QoS 0).
   * Must not block. */
  void (*publish)(void *ctx, zv_topic_t topic, const uint8_t *data, size_t len, bool reliable);
  uint64_t (*now_us)(void *ctx); /* device clock, for the sync reply transmit time */
  void *ctx;
} zv_app_io_t;

typedef struct {
  int8_t wifi_rssi;
  uint32_t free_heap;
} zv_app_health_t;

/* Envelope sources: probes, INA channels, then supervisor, tc, node. */
#define ZV_APP_N_SOURCES (ZV_HW_N_PROBES + ZV_HW_N_INA + 3)
#define ZV_APP_N_APIDS 8

typedef struct {
  zv_app_io_t io;
  bool started;
  bool arm;
  float load_cmd_w; /* last heater LOAD_CMD from the supervisor */
  uint64_t t_sup_us, t_hk_us;
  bool synced;
  double sync_offset_us;
  uint32_t env_seq[ZV_APP_N_SOURCES];
  uint16_t pkt_seq[ZV_APP_N_APIDS];
  struct { uint64_t t_us; uint32_t seq; bool used; } dedup[ZV_APP_DEDUP];
  unsigned dedup_next;
  uint64_t probe_ok_us[ZV_HW_N_PROBES]; /* time of last finite reading, 0 = none */
  uint8_t probe_fail_run[ZV_HW_N_PROBES]; /* consecutive failed cycles (saturates) */
  uint32_t probe_errors;                  /* failed read attempts since boot */
  uint8_t tx[ZV_APP_TX_MAX];
  union { uint64_t align; uint8_t bytes[ZV_APP_SUP_MEM]; } sup_mem;
} zv_app_t;

void zv_app_init(zv_app_t *a, const zv_app_io_t *io);
/* Start the supervisor (zv_init). Returns 0 on success; on failure the heater stays off. */
int zv_app_start(zv_app_t *a, uint64_t t_us, bool self_test_ok);
/* One call per probe per 1 s cycle; temp_c = NaN if the read and its retry failed. NaN is
 * published at once but reaches the supervisor only after ZV_HW_PROBE_FAIL_CYCLES cycles. */
void zv_app_on_probe(zv_app_t *a, unsigned probe, float temp_c, uint64_t t_us);
/* Failed probe read attempts, reported in housekeeping as probe_crc_fail. */
void zv_app_count_probe_errors(zv_app_t *a, unsigned n);
void zv_app_on_power(zv_app_t *a, unsigned ina, float voltage_v, float current_a, uint64_t t_us);
void zv_app_on_tc(zv_app_t *a, const uint8_t *data, size_t len, uint64_t t_rx_us);
void zv_app_set_arm(zv_app_t *a, bool arm, uint64_t t_us);
/* Call every 100 ms. Runs zv_tick and sends 1 Hz housekeeping. */
void zv_app_tick(zv_app_t *a, uint64_t t_us, const zv_app_health_t *h);
/* Power the heater output must have now: the supervisor command, further reduced to 0 by
 * the ARM switch, stale probes on a heated node, or a supervisor that is not running. */
float zv_app_heater_w(const zv_app_t *a, uint64_t t_us);

#endif
