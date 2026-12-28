/* Unit tests of zv_supervisor against the default generated config (lab_rig).
 * Plain C, no framework: each CHECK failure prints the location and the run exits 1.
 * The full rule set is cross-checked against the Python reference by
 * core/tests/test_fw_equivalence.py; these tests pin the key behaviours on target-like
 * code paths and run under ASan/UBSan. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "zv_config_gen.h"
#include "zv_supervisor.h"

static int g_fail, g_checks;
#define CHECK(c)                                                       \
  do {                                                                 \
    g_checks++;                                                        \
    if (!(c)) {                                                        \
      g_fail++;                                                        \
      fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
    }                                                                  \
  } while (0)

#define S 1000000ull   /* 1 s in us */
#define BATT ZV_NODE_BATTERY
#define PANEL ZV_NODE_PANEL_PZ
#define FPGA ZV_NODE_FPGA
#define HEATER ZV_GROUP_HEATER_1
#define B5 ZV_GROUP_BUS_5V
#define B33 ZV_GROUP_BUS_3V3
#define PAYLOAD ZV_GROUP_PAYLOAD

static union { double d; uint64_t u; void *p; unsigned char b[8192]; } g_mem_u; /* aligned storage */
#define g_mem (g_mem_u.b)
static zv_outbuf_t out;

static zv_supervisor_t *fresh(uint64_t t, bool ok) {
  zv_supervisor_t *s = (zv_supervisor_t *)(void *)g_mem;
  zv_outbuf_clear(&out);
  CHECK(zv_sizeof() <= sizeof g_mem);
  CHECK(zv_init(s, t, ok, &out) == 0);
  return s;
}

static int count(zv_out_kind_t k, int code) {
  int i, n = 0;
  for (i = 0; i < out.n; i++)
    if (out.items[i].kind == k && (code < 0 || (int)out.items[i].code == code)) n++;
  return n;
}

static const zv_out_t *find(zv_out_kind_t k, int code, uint8_t group) {
  int i;
  for (i = 0; i < out.n; i++)
    if (out.items[i].kind == k && (code < 0 || (int)out.items[i].code == code) &&
        (group == 0xFF || out.items[i].group == group))
      return &out.items[i];
  return NULL;
}

static void test_boot(void) {
  zv_supervisor_t *s = fresh(0, true);
  int i;
  CHECK(zv_mode(s) == ZV_NOMINAL);
  /* power-up: the BOOT caps are commanded first (heater_1 and payload off), then the self-test */
  CHECK(out.n == 3 && out.items[2].kind == ZV_OUT_MODE_CHANGE && out.items[2].from_mode == ZV_BOOT &&
        out.items[2].to_mode == ZV_NOMINAL && out.items[2].code == ZV_EV_SELF_TEST);
  for (i = 0; i < 2; i++) CHECK(out.items[i].kind == ZV_OUT_LOAD_CMD && out.items[i].value == 0.0f);
  CHECK(find(ZV_OUT_LOAD_CMD, -1, HEATER) && find(ZV_OUT_LOAD_CMD, -1, PAYLOAD));
  CHECK(count(ZV_OUT_EVENT, -1) == 0);
  CHECK(zv_commanded_w(s, HEATER) == 0.0f && zv_commanded_w(s, PAYLOAD) == 0.0f);
  CHECK(zv_commanded_w(s, B5) == 2.0f && zv_commanded_w(s, B33) == 0.8f);
  CHECK(zv_request_load(s, PAYLOAD, 1.5f, true, 0, &out));   /* start-up load after the self-test */

  s = fresh(0, false);   /* failed self-test -> SURVIVAL: switchable loads but bus_3v3 off */
  CHECK(zv_mode(s) == ZV_SURVIVAL);
  CHECK(zv_commanded_w(s, HEATER) == 0.0f && zv_commanded_w(s, PAYLOAD) == 0.0f);
  CHECK(zv_commanded_w(s, B33) == 0.8f);
  CHECK(zv_commanded_w(s, B5) == 2.0f);   /* lab rig: bus_5v is not switchable */
  CHECK(count(ZV_OUT_EVENT, ZV_EV_LOAD_SHED) == 0);   /* nothing was on at power-up */
  CHECK(zv_recover(s, 1 * S, &out) == ZV_RECOVER_OK && zv_mode(s) == ZV_NOMINAL);
}

/* ZV-FDIR-001: heater cut at the first red sample at 1 Hz, no heartbeat at all. */
static void test_red_limit_cut_1hz(void) {
  zv_supervisor_t *s = fresh(0, true);
  uint64_t t;
  float temp = 80.0f;
  CHECK(zv_request_load(s, HEATER, 3.0f, true, 0, &out));
  CHECK(zv_commanded_w(s, HEATER) == 3.0f);
  for (t = 1; t <= 4; t++) {   /* 1 Hz, rising 2.5 C/s; red = 90 C on panel_pz */
    zv_outbuf_clear(&out);
    temp += 2.5f;
    zv_on_thermal(s, PANEL, 0, temp, t * S, &out);
    if (temp >= 90.0f) break;
    CHECK(zv_mode(s) == ZV_NOMINAL);
  }
  CHECK(t == 4 && temp == 90.0f);
  CHECK(zv_mode(s) == ZV_SAFE);
  CHECK(zv_commanded_w(s, HEATER) == 0.0f);
  {
    const zv_out_t *red = find(ZV_OUT_EVENT, ZV_EV_LIMIT_RED, 0xFF);
    const zv_out_t *cut = find(ZV_OUT_LOAD_CMD, -1, HEATER);
    CHECK(red && red->node == PANEL && red->t_us == 4 * S && red->level == 2);
    CHECK(cut && cut->value == 0.0f && cut->t_us == 4 * S);
  }
  /* raising the heater while hot is refused even when authorised */
  zv_outbuf_clear(&out);
  CHECK(!zv_request_load(s, HEATER, 1.0f, true, 4 * S, &out));
  CHECK(out.items[out.n - 1].code == ZV_EV_CMD_BLOCKED && out.items[out.n - 1].detail == ZV_BLOCK_HOT);
  /* recovery refused while above red, accepted once below red - hysteresis */
  CHECK(zv_recover(s, 4 * S, &out) == ZV_RECOVER_BREACH);
  zv_on_thermal(s, PANEL, 0, 88.5f, 5 * S, &out);
  CHECK(zv_recover(s, 5 * S, &out) == ZV_RECOVER_BREACH);   /* still latched (hysteresis) */
  zv_on_thermal(s, PANEL, 0, 87.5f, 6 * S, &out);
  CHECK(zv_recover(s, 6 * S, &out) == ZV_RECOVER_OK && zv_mode(s) == ZV_NOMINAL);
  CHECK(zv_commanded_w(s, HEATER) == 0.0f);   /* shed loads stay off */
}

static void test_persistence_10hz(void) {
  zv_supervisor_t *s = fresh(0, true);
  int i;
  zv_on_heartbeat(s, 0, &out);
  zv_on_thermal(s, FPGA, 0, 84.5f, 0, &out);   /* below red; a jump would fail the rate check */
  for (i = 1; i <= 4; i++) {   /* 0.1 s period: 0.5 s persistence needs 5 samples */
    zv_on_thermal(s, FPGA, 0, 85.0f, (uint64_t)i * 100000u, &out);
    CHECK(zv_mode(s) == ZV_NOMINAL);
  }
  zv_on_thermal(s, FPGA, 0, 85.0f, 500000u, &out);
  CHECK(zv_mode(s) == ZV_SAFE);
}

static void test_host_lost(void) {
  zv_supervisor_t *s = fresh(0, true);
  zv_on_heartbeat(s, 1 * S, &out);
  zv_tick(s, 6 * S, &out);
  CHECK(zv_mode(s) == ZV_NOMINAL);   /* exactly 5 s: not yet */
  zv_outbuf_clear(&out);
  zv_tick(s, 6 * S + 1, &out);
  CHECK(zv_mode(s) == ZV_SAFE && zv_host_lost(s));
  CHECK(out.items[0].code == ZV_EV_HOST_LOST && out.items[1].kind == ZV_OUT_MODE_CHANGE);
  CHECK(zv_commanded_w(s, B5) == 2.0f && zv_commanded_w(s, PAYLOAD) == 0.0f);   /* bus_5v fixed */
  zv_on_heartbeat(s, 7 * S, &out);
  CHECK(!zv_host_lost(s) && zv_mode(s) == ZV_SAFE);   /* SAFE is left only by MODE_RECOVER */
  CHECK(zv_recover(s, 7 * S, &out) == ZV_RECOVER_OK);
  CHECK(zv_recover(s, 7 * S, &out) == ZV_RECOVER_ILLEGAL);
}

static void test_critical_survival(void) {
  zv_supervisor_t *s = fresh(0, true);
  zv_outbuf_clear(&out);
  zv_on_thermal(s, BATT, 0, 76.0f, 1 * S, &out);   /* lab_rig battery critical 75 (60 + 15) */
  CHECK(zv_mode(s) == ZV_SURVIVAL);
  CHECK(count(ZV_OUT_MODE_CHANGE, -1) == 2);       /* NOMINAL -> SAFE -> SURVIVAL */
  CHECK(count(ZV_OUT_EVENT, ZV_EV_CRITICAL) == 1);
  CHECK(out.dropped == 0);
}

static void test_critical_in_boot(void) {
  static zv_config_t cfg;
  zv_supervisor_t *s = (zv_supervisor_t *)(void *)g_mem;
  memcpy(&cfg, &zv_config_default, sizeof cfg);
  cfg.self_test_auto = false;
  zv_outbuf_clear(&out);
  CHECK(zv_init_cfg(s, &cfg, 0, true, &out) == 0 && zv_mode(s) == ZV_BOOT);
  /* only the BOOT caps (heater_1, payload off), no mode change */
  CHECK(out.n == 2 && count(ZV_OUT_LOAD_CMD, -1) == 2 && zv_commanded_w(s, HEATER) == 0.0f);
  CHECK(!zv_request_load(s, PAYLOAD, 1.5f, true, 0, &out));   /* BOOT cap 0 W */
  CHECK(!zv_request_load(s, HEATER, 1.0f, true, 0, &out));
  zv_on_thermal(s, FPGA, 0, 86.0f, 1 * S, &out);   /* red in BOOT: latched, no SAFE from BOOT */
  CHECK(zv_mode(s) == ZV_BOOT);
  CHECK(zv_recover(s, 1 * S, &out) == ZV_RECOVER_BOOT);
  zv_on_thermal(s, BATT, 0, 76.0f, 1 * S, &out);   /* critical in BOOT -> SURVIVAL directly */
  CHECK(zv_mode(s) == ZV_SURVIVAL);

  CHECK(zv_init_cfg(s, &cfg, 0, true, &out) == 0);
  zv_on_thermal(s, FPGA, 0, 86.0f, 1 * S, &out);
  zv_run_self_test(s, true, 2 * S, &out);           /* red present at end of self-test -> SAFE */
  CHECK(zv_mode(s) == ZV_SAFE);
}

static void test_plausibility_and_blind(void) {
  zv_supervisor_t *s = fresh(0, true);
  int i;
  /* two sources on fpga: a NaN isolates one, the other keeps the node trusted */
  zv_on_thermal(s, FPGA, 0, 40.0f, 1 * S, &out);
  zv_on_thermal(s, FPGA, 1, 40.0f, 1 * S, &out);
  zv_outbuf_clear(&out);
  zv_on_thermal(s, FPGA, 1, NAN, 2 * S, &out);
  CHECK(zv_is_isolated(s, FPGA, 1) && !zv_is_blind(s, FPGA) && zv_mode(s) == ZV_DEGRADED);
  CHECK(out.items[0].code == ZV_EV_ISOLATE && out.items[0].action == ZV_ACT_ISOLATE &&
        out.items[0].detail == ZV_CAUSE_NONFINITE && out.items[0].source == 1);
  /* rate spike on the last source -> blind. Its heating groups are bus_3v3 (protected) and
   * bus_5v (not switchable on the lab rig): nothing to shed, both stay on */
  zv_outbuf_clear(&out);
  zv_on_thermal(s, FPGA, 0, 70.0f, 3 * S, &out);
  CHECK(zv_is_blind(s, FPGA));
  CHECK(out.items[0].action == ZV_ACT_SHED && out.items[0].detail == ZV_CAUSE_RATE);
  CHECK(count(ZV_OUT_EVENT, ZV_EV_LOAD_SHED) == 0);
  CHECK(zv_commanded_w(s, B5) == 2.0f && zv_commanded_w(s, B33) == 0.8f);
  CHECK(!zv_request_load(s, B5, 2.5f, true, 3 * S, &out));
  CHECK(out.items[out.n - 1].action == ZV_ACT_REJECTED);
  CHECK(zv_recover(s, 4 * S, &out) == ZV_RECOVER_OK && !zv_is_blind(s, FPGA));
  CHECK(zv_request_load(s, B5, 2.0f, true, 4 * S, &out));    /* unchanged nominal accepted */
  CHECK(!zv_request_load(s, B5, 2.5f, true, 4 * S, &out));   /* fixed group cannot change */

  /* stuck: identical in-range samples for stuck_s (300 s) at 1 Hz */
  s = fresh(0, true);
  for (i = 0; i <= 300; i++) {
    zv_on_heartbeat(s, (uint64_t)i * S, &out);
    zv_on_thermal(s, ZV_NODE_RADIO, 0, 30.0f, (uint64_t)i * S, &out);
    CHECK(zv_is_isolated(s, ZV_NODE_RADIO, 0) == (i == 300));
  }
  /* a quiet but healthy probe toggling one LSB is never stuck */
  s = fresh(0, true);
  for (i = 0; i <= 900; i++) {
    zv_on_heartbeat(s, (uint64_t)i * S, &out);
    zv_on_thermal(s, ZV_NODE_RADIO, 0, (i % 120) ? 30.0f : 30.0625f, (uint64_t)i * S, &out);
  }
  CHECK(!zv_is_isolated(s, ZV_NODE_RADIO, 0));
  /* out-of-range samples neither count towards a stuck run nor become the rate reference:
   * after MODE_RECOVER the first good sample is not a "jump" from 200 C */
  s = fresh(0, true);
  zv_on_thermal(s, ZV_NODE_RADIO, 0, 30.0f, 1 * S, &out);
  zv_on_thermal(s, ZV_NODE_RADIO, 0, 200.0f, 2 * S, &out);
  CHECK(zv_is_blind(s, ZV_NODE_RADIO) && zv_mode(s) == ZV_DEGRADED);
  zv_on_heartbeat(s, 3 * S, &out);
  CHECK(zv_recover(s, 3 * S, &out) == ZV_RECOVER_OK);
  zv_outbuf_clear(&out);
  zv_on_thermal(s, ZV_NODE_RADIO, 0, 30.0625f, 4 * S, &out);
  CHECK(!zv_is_isolated(s, ZV_NODE_RADIO, 0) && zv_mode(s) == ZV_NOMINAL && out.n == 0);
  /* ... the same on a safe node: no second SAFE after recovery */
  s = fresh(0, true);
  zv_on_thermal(s, BATT, 0, 25.0f, 1 * S, &out);
  zv_on_thermal(s, BATT, 0, 200.0f, 2 * S, &out);
  CHECK(zv_mode(s) == ZV_SAFE);
  zv_on_heartbeat(s, 3 * S, &out);
  CHECK(zv_recover(s, 3 * S, &out) == ZV_RECOVER_OK);
  zv_on_thermal(s, BATT, 0, 25.0f, 4 * S, &out);
  CHECK(zv_mode(s) == ZV_NOMINAL && !zv_is_blind(s, BATT));
  /* range: blind safe node (battery) -> SAFE */
  s = fresh(0, true);
  zv_on_thermal(s, BATT, 0, 200.0f, 1 * S, &out);
  CHECK(zv_is_blind(s, BATT) && zv_mode(s) == ZV_SAFE);
  /* external L0 on a whole node */
  s = fresh(0, true);
  zv_on_external_l0(s, PANEL, 0xFF, ZV_CAUSE_STUCK, 1 * S, &out);
  CHECK(zv_is_blind(s, PANEL) && zv_mode(s) == ZV_DEGRADED);
}

static void test_overcurrent(void) {
  zv_supervisor_t *s = fresh(0, true);
  zv_on_heartbeat(s, 0, &out);
  zv_on_power(s, PAYLOAD, 2.1f, 0, &out);           /* 1.5 + 0.5 margin < 2.1 */
  zv_on_power(s, PAYLOAD, 2.1f, 1 * S, &out);
  CHECK(zv_mode(s) == ZV_NOMINAL);
  zv_outbuf_clear(&out);
  zv_on_power(s, PAYLOAD, 2.1f, 2 * S, &out);
  CHECK(zv_mode(s) == ZV_SAFE && zv_is_faulted(s, PAYLOAD) && zv_commanded_w(s, PAYLOAD) == 0.0f);
  CHECK(out.items[0].code == ZV_EV_OVERCURRENT && out.items[0].action == ZV_ACT_SHED);
  CHECK(zv_recover(s, 2 * S, &out) == ZV_RECOVER_BREACH);
  zv_on_power(s, PAYLOAD, 0.0f, 3 * S, &out);
  CHECK(zv_recover(s, 3 * S, &out) == ZV_RECOVER_OK && !zv_is_faulted(s, PAYLOAD));
}

/* SAFE must not command bus_5v below what the board draws (2.06 W, no switch): no false
 * FDIR_OVERCURRENT 2 s after SAFE. A real 5 V overcurrent still goes SAFE, without shedding. */
static void test_safe_with_unswitchable_5v(void) {
  zv_supervisor_t *s = fresh(0, true);
  int i;
  zv_on_heartbeat(s, 0, &out);
  zv_tick(s, 6 * S, &out);   /* host lost -> SAFE */
  CHECK(zv_mode(s) == ZV_SAFE && zv_commanded_w(s, B5) == 2.0f);
  zv_outbuf_clear(&out);
  for (i = 0; i < 10; i++) zv_on_power(s, B5, 2.06f, (uint64_t)(6 + i) * S, &out);
  CHECK(count(ZV_OUT_EVENT, ZV_EV_OVERCURRENT) == 0 && !zv_is_faulted(s, B5));
  s = fresh(0, true);
  zv_on_heartbeat(s, 0, &out);
  zv_outbuf_clear(&out);
  for (i = 0; i <= 2; i++) zv_on_power(s, B5, 3.0f, (uint64_t)i * S, &out);
  CHECK(zv_mode(s) == ZV_SAFE && !zv_is_faulted(s, B5) && zv_commanded_w(s, B5) == 2.0f);
  CHECK(find(ZV_OUT_EVENT, ZV_EV_OVERCURRENT, B5)->action == ZV_ACT_SAFE);
}

static void test_interlocks_and_caps(void) {
  zv_supervisor_t *s = fresh(0, true);
  CHECK(!zv_request_load(s, HEATER, 1.0f, false, 0, &out));           /* raw heater increase */
  CHECK(out.items[out.n - 1].detail == ZV_BLOCK_HEATER);
  CHECK(!zv_request_load(s, PAYLOAD, 11.0f, false, 0, &out));          /* > max_load_w */
  CHECK(out.items[out.n - 1].detail == ZV_BLOCK_MAX_LOAD);
  CHECK(!zv_request_load(s, PAYLOAD, 2.5f, false, 0, &out));           /* > 1.5 * 1.5 */
  CHECK(out.items[out.n - 1].detail == ZV_BLOCK_HAZARD);
  CHECK(zv_request_load(s, PAYLOAD, 2.5f, true, 0, &out));             /* authorised: ok */
  CHECK(zv_request_load(s, PAYLOAD, 1.0f, false, 0, &out));            /* reductions always ok */
  CHECK(!zv_request_load(s, B5, 1.0f, true, 0, &out));                 /* fixed group rejected */
  CHECK(out.items[out.n - 1].action == ZV_ACT_REJECTED);
  CHECK(!zv_request_load(s, B5, 2.5f, true, 0, &out));                 /* fixed group rejected */
  CHECK(out.items[out.n - 1].action == ZV_ACT_REJECTED);
  CHECK(!zv_request_load(s, B5, -1.0f, true, 0, &out));
  CHECK(out.items[out.n - 1].action == ZV_ACT_REJECTED);
  CHECK(!zv_request_load(s, 7, 1.0f, true, 0, &out));
  CHECK(out.items[out.n - 1].group == 0xFF);
  zv_tick(s, 10 * S, &out);                                            /* host lost -> SAFE */
  CHECK(zv_mode(s) == ZV_SAFE);
  zv_outbuf_clear(&out);
  CHECK(zv_request_load(s, B5, 2.0f, true, 10 * S, &out));   /* bus_5v not switchable: never capped */
  CHECK(out.n == 1 && out.items[0].kind == ZV_OUT_LOAD_CMD && out.items[0].value == 2.0f);
  CHECK(!zv_request_load(s, PAYLOAD, 1.0f, true, 10 * S, &out));       /* cap 0: blocked */
  CHECK(zv_request_load(s, B33, 1.0f, true, 10 * S, &out));            /* unrestricted */
}

static void test_outbuf_and_names(void) {
  zv_outbuf_t small;
  zv_supervisor_t *s = zv_static_instance();
  int i;
  CHECK(zv_init(s, 0, true, NULL) == 0);   /* NULL out = discard */
  zv_outbuf_clear(&small);
  for (i = 0; i < ZV_MAX_OUT + 3; i++) zv_request_load(s, B5, 1.0f, true, 0, &small);
  CHECK(small.n == ZV_MAX_OUT && small.dropped == 3);
  CHECK(strcmp(zv_node_name(s, BATT), "battery") == 0);
  CHECK(zv_group_index(s, "heater_1") == HEATER && zv_node_index(s, "nope") == 0xFF);
  CHECK(strcmp(zv_event_name(ZV_EV_CRITICAL), "FDIR_LIMIT_RED") == 0);
  CHECK(strcmp(zv_mode_name(ZV_SURVIVAL), "SURVIVAL") == 0);
  CHECK(zv_node_name(s, 200) == NULL && zv_commanded_w(s, 200) == 0.0f);
}

int main(void) {
  test_boot();
  test_red_limit_cut_1hz();
  test_persistence_10hz();
  test_host_lost();
  test_critical_survival();
  test_critical_in_boot();
  test_plausibility_and_blind();
  test_overcurrent();
  test_interlocks_and_caps();
  test_safe_with_unswitchable_5v();
  test_outbuf_and_names();
  printf("zv_supervisor: %d checks, %d failed; sizeof(state) = %u bytes, sizeof(zv_outbuf_t) = %u bytes\n",
         g_checks, g_fail, (unsigned)zv_sizeof(), (unsigned)sizeof(zv_outbuf_t));
  return g_fail ? 1 : 0;
}
