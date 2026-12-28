#include "zv_app.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pb_decode.h"
#include "pb_encode.h"
#include "zv_ccsds.h"
#include "zvezda.pb.h"

#if defined(__has_include)
#if __has_include("zv_config_gen.h")
#include "zv_config_gen.h"
#define ZV_HW_CHECK_SUPERVISOR_CONFIG
#include "zv_hw_config.h" /* include guard: the checks below need a second pass */
#endif
#endif

#define BODY_OFF (ZV_CCSDS_HEADER_LEN + ZV_CCSDS_TIME_LEN)
#define SRC_SUP (ZV_HW_N_PROBES + ZV_HW_N_INA)
#define SRC_TC (SRC_SUP + 1)
#define SRC_NODE (SRC_SUP + 2)

/* APIDs: core/zvezda/ccsds/apids.py */
enum { A_THERMAL, A_POWER, A_EVENT, A_MODE, A_HK, A_TC_REPORT, A_LOAD_CMD };
static const uint16_t APIDS[] = {0x010, 0x011, 0x020, 0x021, 0x030, 0x040, 0x050};

_Static_assert(ZV_HW_N_NODES <= ZV_MAX_NODES, "too many nodes");
_Static_assert(ZV_HW_N_GROUPS <= ZV_MAX_GROUPS, "too many groups");

/* One working envelope each way: single-threaded use, too large for small task stacks. */
static zvezda_v1_Envelope tx_env, rx_env;

static void copy_str(char *dst, size_t cap, const char *src) { snprintf(dst, cap, "%s", src); }

static zvezda_v1_Envelope *new_env(uint64_t t_us, pb_size_t which) {
  memset(&tx_env, 0, sizeof tx_env);
  tx_env.schema_version = 1;
  tx_env.kind = zvezda_v1_SourceKind_SOURCE_KIND_HW;
  tx_env.t_sample_device_us = t_us; /* t_aligned_us is filled by the ground */
  tx_env.which_payload = which;
  return &tx_env;
}

static void send(zv_app_t *a, unsigned source, const char *source_id, unsigned apid,
                 zv_topic_t topic, bool reliable) {
  copy_str(tx_env.source_id, sizeof tx_env.source_id, source_id);
  tx_env.seq = a->env_seq[source]++;
  pb_ostream_t os = pb_ostream_from_buffer(a->tx + BODY_OFF, sizeof a->tx - ZV_CCSDS_OVERHEAD);
  if (!pb_encode(&os, zvezda_v1_Envelope_fields, &tx_env)) return;
  int n = zv_ccsds_encode(a->tx, sizeof a->tx, APIDS[apid], a->pkt_seq[apid],
                          tx_env.t_sample_device_us, a->tx + BODY_OFF, os.bytes_written,
                          ZV_CCSDS_TM);
  if (n <= 0) return;
  a->pkt_seq[apid] = (uint16_t)((a->pkt_seq[apid] + 1) & 0x3FFF);
  a->io.publish(a->io.ctx, topic, a->tx, (size_t)n, reliable);
}

static void hk_put(zvezda_v1_Housekeeping *hk, const char *key, double value) {
  if (hk->params_count >= sizeof hk->params / sizeof hk->params[0]) return;
  zvezda_v1_Housekeeping_ParamsEntry *e = &hk->params[hk->params_count++];
  copy_str(e->key, sizeof e->key, key);
  e->value = value;
}

/* ------------------------------------------------- Event.data (google.protobuf.Struct) */
typedef struct {
  const char *channel, *action;
  double value, limit;
} event_data_t;

static bool struct_entry(pb_ostream_t *os, const char *key, const char *text, double number) {
  uint8_t val[96], entry[128];
  pb_ostream_t v = pb_ostream_from_buffer(val, sizeof val);
  if (text) { /* Value.string_value = 3 */
    if (!pb_encode_tag(&v, PB_WT_STRING, 3) ||
        !pb_encode_string(&v, (const pb_byte_t *)text, strlen(text))) return false;
  } else { /* Value.number_value = 2 */
    if (!pb_encode_tag(&v, PB_WT_64BIT, 2) || !pb_encode_fixed64(&v, &number)) return false;
  }
  pb_ostream_t e = pb_ostream_from_buffer(entry, sizeof entry);
  return pb_encode_tag(&e, PB_WT_STRING, 1) &&
         pb_encode_string(&e, (const pb_byte_t *)key, strlen(key)) &&
         pb_encode_tag(&e, PB_WT_STRING, 2) && pb_encode_string(&e, val, v.bytes_written) &&
         pb_encode_tag(os, PB_WT_STRING, 1) && /* Struct.fields = 1 */
         pb_encode_string(os, entry, e.bytes_written);
}

static bool encode_event_data(pb_ostream_t *os, const pb_field_t *field, void *const *arg) {
  const event_data_t *d = (const event_data_t *)*arg;
  uint8_t buf[256];
  pb_ostream_t s = pb_ostream_from_buffer(buf, sizeof buf);
  return struct_entry(&s, "action", d->action, 0) && struct_entry(&s, "channel", d->channel, 0) &&
         struct_entry(&s, "limit", NULL, d->limit) && struct_entry(&s, "value", NULL, d->value) &&
         pb_encode_tag_for_field(os, field) && pb_encode_string(os, buf, s.bytes_written);
}

/* ------------------------------------------------------------- supervisor outputs */
static void send_event(zv_app_t *a, const zv_out_t *o) {
  static const char *const ACTIONS[] = {"",        "warn",    "shed",    "safe",    "survival",
                                        "isolate", "blocked", "clamped", "rejected"};
  zvezda_v1_Envelope *env = new_env(o->t_us, zvezda_v1_Envelope_event_tag);
  zvezda_v1_Event *ev = &env->payload.event;
  event_data_t d = {0};
  char channel[48] = "";
  if (o->node < ZV_HW_N_NODES)
    snprintf(channel, sizeof channel, "thermal.%s", zv_hw_node_names[o->node]);
  else if (o->group < ZV_HW_N_GROUPS)
    snprintf(channel, sizeof channel, "power.%s", zv_hw_group_names[o->group]);
  else if (o->code == ZV_EV_HOST_LOST)
    copy_str(channel, sizeof channel, "host.heartbeat");

  const char *code = zv_event_name(o->code);
  copy_str(ev->code, sizeof ev->code, code ? code : "FDIR_UNKNOWN");
  ev->severity = (zvezda_v1_Severity)(o->severity + 1); /* zv INFO=0, proto INFO=1 */
  copy_str(ev->subsystem, sizeof ev->subsystem, "fdir");
  copy_str(ev->channel, sizeof ev->channel, channel);
  /* %.6g bounds the width of any float */
  snprintf(ev->message, sizeof ev->message, "%.23s %.47s value %.6g limit %.6g", ev->code, channel,
           (double)o->value, (double)o->limit);
  snprintf(ev->level, sizeof ev->level, "L%u", o->level % 10u);
  d.channel = ev->channel;
  d.action = o->action < sizeof ACTIONS / sizeof ACTIONS[0] ? ACTIONS[o->action] : "";
  d.value = o->value;
  d.limit = o->limit;
  ev->data.funcs.encode = encode_event_data;
  ev->data.arg = &d;
  send(a, SRC_SUP, "onboard.supervisor", A_EVENT, ZV_TOPIC_TM, true);
}

static zvezda_v1_Mode pb_mode(zv_mode_t m) { return (zvezda_v1_Mode)((int)m + 1); }

static void drain(zv_app_t *a, const zv_outbuf_t *out) {
  for (unsigned i = 0; i < out->n && i < ZV_MAX_OUT; i++) {
    const zv_out_t *o = &out->items[i];
    if (o->kind == ZV_OUT_LOAD_CMD) {
      if (o->group >= ZV_HW_N_GROUPS) continue;
      if (o->group == ZV_HW_HEATER_GROUP) a->load_cmd_w = o->value;
      zvezda_v1_Envelope *env = new_env(o->t_us, zvezda_v1_Envelope_load_cmd_tag);
      copy_str(env->payload.load_cmd.group, sizeof env->payload.load_cmd.group,
               zv_hw_group_names[o->group]);
      env->payload.load_cmd.power_w = o->value;
      send(a, SRC_SUP, "onboard.supervisor", A_LOAD_CMD, ZV_TOPIC_TM, true);
    } else if (o->kind == ZV_OUT_EVENT) {
      send_event(a, o);
    } else if (o->kind == ZV_OUT_MODE_CHANGE) {
      zvezda_v1_Envelope *env = new_env(o->t_us, zvezda_v1_Envelope_mode_tag);
      zvezda_v1_ModeChange *m = &env->payload.mode;
      m->from_mode = pb_mode(o->from_mode);
      m->to_mode = pb_mode(o->to_mode);
      const char *reason = zv_event_name(o->code);
      if (o->from_mode == ZV_BOOT && o->to_mode == ZV_NOMINAL) reason = "self-test ok";
      else if (o->code == ZV_EV_RECOVER) reason = "ground MODE_RECOVER";
      else if (!reason) reason = "FDIR_UNKNOWN";
      copy_str(m->reason, sizeof m->reason, reason);
      send(a, SRC_SUP, "onboard.supervisor", A_MODE, ZV_TOPIC_TM, true);
    }
  }
}

/* Supervisor time never goes backwards. */
static uint64_t sup_time(zv_app_t *a, uint64_t t_us) {
  if (t_us > a->t_sup_us) a->t_sup_us = t_us;
  return a->t_sup_us;
}

static zv_supervisor_t *sup(const zv_app_t *a) {
  return (zv_supervisor_t *)(void *)((zv_app_t *)a)->sup_mem.bytes;
}

/* ------------------------------------------------------------------- public API */
void zv_app_init(zv_app_t *a, const zv_app_io_t *io) {
  memset(a, 0, sizeof *a);
  a->io = *io;
}

int zv_app_start(zv_app_t *a, uint64_t t_us, bool self_test_ok) {
  if (a->started) return 0;
  if (zv_sizeof() > sizeof a->sup_mem.bytes) return -1;
  zv_outbuf_t out = {0};
  if (zv_init(sup(a), sup_time(a, t_us), self_test_ok, &out) != 0) return -1;
  a->started = true;
  a->load_cmd_w = 0.0f;
  drain(a, &out);
  /* The supervisor powers up at the BOOT caps (heaters off). After the self-test, command
   * the start-up (nominal) loads, exactly like the virtual rig; heater_1's nominal is 0 W. */
  const zv_config_t *cfg = zv_config(sup(a));
  for (uint8_t g = 0; g < ZV_HW_N_GROUPS; g++) {
    zv_outbuf_t o = {0};
    (void)zv_request_load(sup(a), g, (float)cfg->nominal_w[g], true, a->t_sup_us, &o);
    drain(a, &o);
  }
  return 0;
}

void zv_app_on_probe(zv_app_t *a, unsigned probe, float temp_c, uint64_t t_us) {
  if (probe >= ZV_HW_N_PROBES) return;
  unsigned node = zv_hw_probes[probe].node;
  bool failed = !isfinite(temp_c);
  a->probe_ok_us[probe] = failed ? 0 : t_us; /* the heater gate reacts at once */
  if (!failed) a->probe_fail_run[probe] = 0;
  else if (a->probe_fail_run[probe] < UINT8_MAX) a->probe_fail_run[probe]++;
  char source[32];
  snprintf(source, sizeof source, "hw.probe.%s", zv_hw_node_names[node]);
  zvezda_v1_Envelope *env = new_env(t_us, zvezda_v1_Envelope_thermal_tag);
  copy_str(env->payload.thermal.node, sizeof env->payload.thermal.node, zv_hw_node_names[node]);
  env->payload.thermal.temp_c = temp_c;
  send(a, probe, source, A_THERMAL, ZV_TOPIC_TM, false);
  /* A transient must not isolate the probe (that lasts until MODE_RECOVER). */
  if (!a->started || (failed && a->probe_fail_run[probe] < ZV_HW_PROBE_FAIL_CYCLES)) return;
  zv_outbuf_t out = {0};
  zv_on_thermal(sup(a), (uint8_t)node, 0, temp_c, sup_time(a, t_us), &out);
  drain(a, &out);
}

void zv_app_count_probe_errors(zv_app_t *a, unsigned n) { a->probe_errors += n; }

void zv_app_on_power(zv_app_t *a, unsigned ina, float voltage_v, float current_a, uint64_t t_us) {
  if (ina >= ZV_HW_N_INA) return;
  unsigned group = zv_hw_ina[ina].group;
  float power_w = voltage_v * current_a;
  char source[32];
  snprintf(source, sizeof source, "hw.power.%s", zv_hw_group_names[group]);
  zvezda_v1_Envelope *env = new_env(t_us, zvezda_v1_Envelope_power_tag);
  zvezda_v1_PowerReading *p = &env->payload.power;
  copy_str(p->channel, sizeof p->channel, zv_hw_group_names[group]);
  p->voltage_v = voltage_v;
  p->current_a = current_a;
  p->power_w = power_w;
  send(a, ZV_HW_N_PROBES + ina, source, A_POWER, ZV_TOPIC_TM, false);
  if (!a->started) return;
  zv_outbuf_t out = {0};
  zv_on_power(sup(a), (uint8_t)group, power_w, sup_time(a, t_us), &out);
  drain(a, &out);
}

void zv_app_set_arm(zv_app_t *a, bool arm, uint64_t t_us) {
  a->arm = arm;
  if (arm || !a->started) return;
  /* Zero the command too, so that re-arming never resumes heating by itself. */
  if (a->load_cmd_w > 0.0f || zv_commanded_w(sup(a), ZV_HW_HEATER_GROUP) > 0.0f) {
    zv_outbuf_t out = {0};
    (void)zv_request_load(sup(a), ZV_HW_HEATER_GROUP, 0.0f, true, sup_time(a, t_us), &out);
    a->load_cmd_w = 0.0f;
    drain(a, &out);
  }
}

float zv_app_heater_w(const zv_app_t *a, uint64_t t_us) {
  if (!a->started || !a->arm) return 0.0f;
  uint32_t fresh = 0;
  for (unsigned i = 0; i < ZV_HW_N_PROBES; i++) {
    uint64_t t = a->probe_ok_us[i];
    if (t && (t_us <= t || t_us - t <= ZV_APP_FRESH_US)) fresh |= 1u << zv_hw_probes[i].node;
  }
  if ((fresh & ZV_HW_HEATED_NODE_MASK) != ZV_HW_HEATED_NODE_MASK) return 0.0f;
  /* min() of the two can only reduce: covers a LOAD_CMD lost to a full output buffer. */
  float w = a->load_cmd_w, c = zv_commanded_w(sup(a), ZV_HW_HEATER_GROUP);
  if (!(c >= w)) w = c;
  if (!(w > 0.0f)) return 0.0f;
  return w > ZV_HW_HEATER_MAX_W ? ZV_HW_HEATER_MAX_W : w;
}

void zv_app_tick(zv_app_t *a, uint64_t t_us, const zv_app_health_t *h) {
  if (a->started) {
    zv_outbuf_t out = {0};
    zv_tick(sup(a), sup_time(a, t_us), &out);
    drain(a, &out);
  }
  if (a->t_hk_us && (t_us < a->t_hk_us || t_us - a->t_hk_us < 1000000u)) return;
  a->t_hk_us = t_us;
  zvezda_v1_Envelope *env = new_env(t_us, zvezda_v1_Envelope_housekeeping_tag);
  zvezda_v1_Housekeeping *hk = &env->payload.housekeeping;
  /* mode uses the protobuf Mode numbering (BOOT = 1 ... SURVIVAL = 5) */
  hk_put(hk, "mode", pb_mode(a->started ? zv_mode(sup(a)) : ZV_BOOT));
  hk_put(hk, "arm_switch", a->arm ? 1 : 0);
  hk_put(hk, "wifi_rssi", h->wifi_rssi);
  hk_put(hk, "heap", h->free_heap);
  hk_put(hk, "uptime_s", (double)(t_us / 1000000u));
  hk_put(hk, "heater_w", zv_app_heater_w(a, t_us));
  hk_put(hk, "probe_crc_fail", a->probe_errors);
  if (a->synced) hk_put(hk, "sync_offset_us", a->sync_offset_us);
  send(a, SRC_NODE, "hw." ZV_HW_NODE_ID, A_HK, ZV_TOPIC_TM, false);
}

/* ------------------------------------------------------------------ telecommands */
static void report(zv_app_t *a, uint64_t t_us, uint32_t tc_id, const char *stage,
                   const char *detail) {
  zvezda_v1_Envelope *env = new_env(t_us, zvezda_v1_Envelope_tc_report_tag);
  env->payload.tc_report.tc_id = tc_id;
  copy_str(env->payload.tc_report.stage, sizeof env->payload.tc_report.stage, stage);
  copy_str(env->payload.tc_report.detail, sizeof env->payload.tc_report.detail, detail);
  send(a, SRC_TC, "onboard.tc", A_TC_REPORT, ZV_TOPIC_TC_ACK, true);
}

/* MQTT QoS 1 may deliver twice. */
static bool duplicate(zv_app_t *a, uint64_t t_us, uint32_t seq) {
  for (unsigned i = 0; i < ZV_APP_DEDUP; i++)
    if (a->dedup[i].used && a->dedup[i].t_us == t_us && a->dedup[i].seq == seq) return true;
  a->dedup[a->dedup_next].used = true;
  a->dedup[a->dedup_next].t_us = t_us;
  a->dedup[a->dedup_next].seq = seq;
  a->dedup_next = (a->dedup_next + 1) % ZV_APP_DEDUP;
  return false;
}

static void tc_load(zv_app_t *a, const zvezda_v1_LoadCommand *c, uint32_t id, uint64_t t_us) {
  unsigned g = 0;
  while (g < ZV_HW_N_GROUPS && strcmp(c->group, zv_hw_group_names[g]) != 0) g++;
  float w = (float)c->power_w;
  const char *why = NULL;
  if (g == ZV_HW_N_GROUPS) why = "unknown load group";
  else if (!isfinite(w) || w < 0.0f) why = "power_w out of range";
  else if (!a->started) why = "supervisor not started";
  else if (g == ZV_HW_HEATER_GROUP && w > ZV_HW_HEATER_MAX_W) why = "above heater maximum";
  else if (!a->arm && w > 0.0f &&
           (g == ZV_HW_HEATER_GROUP || w > zv_commanded_w(sup(a), (uint8_t)g)))
    why = "physical arm switch is off";
  if (why) {
    report(a, t_us, id, "REJECTED", why);
    return;
  }
  report(a, t_us, id, "ACCEPTED", "SET_LOAD");
  zv_outbuf_t out = {0};
  bool ok = zv_request_load(sup(a), (uint8_t)g, w, true, sup_time(a, t_us), &out);
  drain(a, &out);
  report(a, t_us, id, ok ? "COMPLETED" : "FAILED", ok ? "SET_LOAD" : "blocked or clamped by FDIR");
}

static const double *hk_get(const zvezda_v1_Housekeeping *hk, const char *key) {
  for (unsigned i = 0; i < hk->params_count; i++)
    if (strcmp(hk->params[i].key, key) == 0) return &hk->params[i].value;
  return NULL;
}

void zv_app_on_tc(zv_app_t *a, const uint8_t *data, size_t len, uint64_t t_rx_us) {
  zv_ccsds_packet_t pkt;
  if (len > ZV_APP_TC_MAX || zv_ccsds_decode(data, len, &pkt) != ZV_CCSDS_OK ||
      pkt.packet_type != ZV_CCSDS_TC) return;
  memset(&rx_env, 0, sizeof rx_env);
  pb_istream_t is = pb_istream_from_buffer(pkt.payload, pkt.payload_len);
  if (!pb_decode(&is, zvezda_v1_Envelope_fields, &rx_env)) return;
  uint32_t id = rx_env.seq; /* tc_id = envelope seq of the telecommand */

  if (rx_env.which_payload == zvezda_v1_Envelope_load_cmd_tag && pkt.apid == APIDS[A_LOAD_CMD]) {
    if (!duplicate(a, pkt.t_us, id)) tc_load(a, &rx_env.payload.load_cmd, id, t_rx_us);
    return;
  }
  if (rx_env.which_payload != zvezda_v1_Envelope_housekeeping_tag || pkt.apid != APIDS[A_HK]) {
    report(a, t_rx_us, id, "REJECTED", "unsupported telecommand");
    return;
  }
  const zvezda_v1_Housekeeping *hk = &rx_env.payload.housekeeping;
  const double *sync = hk_get(hk, "time_sync_req");
  if (sync) {
    double t_ground = *sync;
    a->synced = true;
    a->sync_offset_us = (double)t_rx_us - t_ground; /* includes one-way latency */
    uint64_t t_tx = a->io.now_us(a->io.ctx);
    zvezda_v1_Envelope *env = new_env(t_tx, zvezda_v1_Envelope_housekeeping_tag);
    zvezda_v1_Housekeeping *r = &env->payload.housekeeping;
    hk_put(r, "t_ground_us", t_ground);
    hk_put(r, "t_dev_rx_us", (double)t_rx_us);
    hk_put(r, "t_dev_tx_us", (double)t_tx);
    send(a, SRC_NODE, "hw." ZV_HW_NODE_ID, A_HK, ZV_TOPIC_SYNC, false);
    return;
  }
  const double *recover = hk_get(hk, "mode_recover");
  if (hk_get(hk, "ground_heartbeat") && a->started) {
    zv_outbuf_t out = {0};
    zv_on_heartbeat(sup(a), sup_time(a, t_rx_us), &out);
    drain(a, &out);
  }
  if (recover && isfinite(*recover) && *recover >= 0.5 && !duplicate(a, pkt.t_us, id)) {
    if (!a->started) {
      report(a, t_rx_us, id, "REJECTED", "supervisor not started");
      return;
    }
    zv_outbuf_t out = {0};
    int blocker = zv_recover(sup(a), sup_time(a, t_rx_us), &out);
    drain(a, &out);
    if (blocker) {
      const char *why = blocker == ZV_RECOVER_ILLEGAL  ? "nothing to recover from this mode"
                        : blocker == ZV_RECOVER_BREACH ? "limit breach active"
                        : blocker == ZV_RECOVER_BOOT   ? "self-test not complete"
                                                       : "recover refused";
      report(a, t_rx_us, id, "REJECTED", why);
    } else {
      report(a, t_rx_us, id, "ACCEPTED", "MODE_RECOVER");
      report(a, t_rx_us, id, "COMPLETED", "MODE_RECOVER");
    }
  }
}
