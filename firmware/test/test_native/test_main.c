/* pio test -e native : portable firmware logic on the host. */
#include <math.h>
#include <string.h>
#include <unity.h>

#include "pb_decode.h"
#include "pb_encode.h"
#include "zv_app.h"
#include "zv_ccsds.h"
#include "zv_sensors.h"
#include "zvezda.pb.h"

void setUp(void) {}
void tearDown(void) {}

/* ---------------------------------------------------------------- CCSDS */
static void test_crc16_check_value(void) {
  TEST_ASSERT_EQUAL_HEX16(0x29B1, zv_crc16((const uint8_t *)"123456789", 9));
}

static void test_ccsds_round_trip_and_errors(void) {
  uint8_t buf[64];
  const uint8_t payload[] = {1, 2, 3, 4, 5};
  int n = zv_ccsds_encode(buf, sizeof buf, 0x50, 0x3FFF, 0x0102030405060708ull, payload, 5, 1);
  TEST_ASSERT_EQUAL_INT(21, n);
  zv_ccsds_packet_t p;
  TEST_ASSERT_EQUAL_INT(ZV_CCSDS_OK, zv_ccsds_decode(buf, (size_t)n, &p));
  TEST_ASSERT_EQUAL_UINT16(0x50, p.apid);
  TEST_ASSERT_EQUAL_UINT16(0x3FFF, p.seq);
  TEST_ASSERT_EQUAL_UINT8(1, p.packet_type);
  TEST_ASSERT_TRUE(p.t_us == 0x0102030405060708ull);
  TEST_ASSERT_EQUAL_MEMORY(payload, p.payload, 5);
  TEST_ASSERT_EQUAL_INT(ZV_CCSDS_E_LENGTH, zv_ccsds_decode(buf, (size_t)n - 1, &p));
  buf[15] ^= 1;
  TEST_ASSERT_EQUAL_INT(ZV_CCSDS_E_CRC, zv_ccsds_decode(buf, (size_t)n, &p));
  TEST_ASSERT_EQUAL_INT(ZV_CCSDS_E_LENGTH, zv_ccsds_encode(buf, 20, 1, 0, 0, payload, 5, 0));
  TEST_ASSERT_EQUAL_INT(ZV_CCSDS_E_ARG, zv_ccsds_encode(buf, 64, 0x800, 0, 0, payload, 5, 0));
}

/* ---------------------------------------------------------------- sensors */
static void scratch(uint8_t s[9], int16_t raw) {
  const uint8_t base[8] = {(uint8_t)raw, (uint8_t)((uint16_t)raw >> 8), 0x4B, 0x46,
                           0x7F, 0xFF, 0x0C, 0x10};
  memcpy(s, base, 8);
  s[8] = zv_crc8(s, 8);
}

static void test_ds18b20(void) {
  uint8_t s[9];
  scratch(s, 0x0191);
  TEST_ASSERT_EQUAL_FLOAT(25.0625f, zv_ds18b20_temp(s));
  scratch(s, -162); /* 0xFF5E */
  TEST_ASSERT_EQUAL_FLOAT(-10.125f, zv_ds18b20_temp(s));
  s[0] ^= 1;
  TEST_ASSERT_TRUE(isnan(zv_ds18b20_temp(s)));
  memset(s, 0, 9); /* shorted bus: CRC matches, must still fail */
  TEST_ASSERT_TRUE(isnan(zv_ds18b20_temp(s)));
  memset(s, 0xFF, 9);
  TEST_ASSERT_TRUE(isnan(zv_ds18b20_temp(s)));
}

/* Fake 1-Wire bus with several devices answering Search ROM. */
typedef struct {
  uint8_t rom[3][8];
  int n, bit, phase, cmd_bits;
  uint8_t cmd;
  bool active[3];
} fake_bus_t;

static bool fb_reset(void *c) {
  fake_bus_t *f = c;
  f->bit = f->phase = f->cmd_bits = 0;
  f->cmd = 0;
  for (int i = 0; i < f->n; i++) f->active[i] = true;
  return f->n > 0;
}
static int rom_bit(const uint8_t *rom, int bit) { return (rom[bit / 8] >> (bit % 8)) & 1; }
static void fb_write(void *c, int b) {
  fake_bus_t *f = c;
  if (f->cmd_bits < 8) {
    f->cmd |= (uint8_t)(b << f->cmd_bits++);
    return;
  }
  for (int i = 0; i < f->n; i++)
    if (rom_bit(f->rom[i], f->bit) != b) f->active[i] = false;
  f->bit++;
  f->phase = 0;
}
static int fb_read(void *c) {
  fake_bus_t *f = c;
  int v = 1;
  for (int i = 0; i < f->n; i++)
    if (f->active[i]) v &= f->phase ? !rom_bit(f->rom[i], f->bit) : rom_bit(f->rom[i], f->bit);
  f->phase ^= 1;
  return v;
}

static void test_onewire_search_finds_all(void) {
  fake_bus_t f = {.n = 3};
  const uint8_t serial[3][6] = {{1, 2, 3, 4, 5, 6}, {0xFF, 2, 3, 4, 5, 6}, {1, 2, 3, 4, 5, 0x80}};
  for (int i = 0; i < 3; i++) {
    f.rom[i][0] = 0x28;
    memcpy(&f.rom[i][1], serial[i], 6);
    f.rom[i][7] = zv_crc8(f.rom[i], 7);
  }
  zv_onewire_t ow = {fb_reset, fb_write, fb_read, &f};
  uint8_t found[8][8];
  TEST_ASSERT_EQUAL_INT(3, zv_ow_search(&ow, found, 8));
  for (int i = 0; i < 3; i++) {
    int hit = 0;
    for (int k = 0; k < 3; k++) hit += memcmp(found[k], f.rom[i], 8) == 0;
    TEST_ASSERT_EQUAL_INT(1, hit);
  }
  f.n = 0;
  TEST_ASSERT_EQUAL_INT(0, zv_ow_search(&ow, found, 8));
}

static void test_ina226_and_duty(void) {
  TEST_ASSERT_EQUAL_FLOAT(5.0f, zv_ina226_bus_v(4000));
  TEST_ASSERT_EQUAL_FLOAT(0.4f, zv_ina226_current_a(16000, 0.1f, 1.0f));
  TEST_ASSERT_EQUAL_FLOAT(-0.025f, zv_ina226_current_a(-1000, 0.1f, 1.0f));
  TEST_ASSERT_EQUAL_UINT32(512, zv_heater_duty(2.5f, 5.0f, 5.0f, 1024));
  TEST_ASSERT_EQUAL_UINT32(512, zv_heater_duty(99.0f, 10.0f, 5.0f, 1024));
  TEST_ASSERT_EQUAL_UINT32(0, zv_heater_duty(NAN, 5.0f, 5.0f, 1024));
  TEST_ASSERT_EQUAL_UINT32(0, zv_heater_duty(-1.0f, 5.0f, 5.0f, 1024));
  TEST_ASSERT_EQUAL_UINT32(0, zv_heater_duty(INFINITY, 5.0f, 5.0f, 1024));
}

/* ---------------------------------------------------------------- node app */
static zv_app_t app;
static uint64_t now;
static char last_stage[12];
static int n_published;

static void cap_publish(void *c, zv_topic_t topic, const uint8_t *d, size_t len, bool rel) {
  (void)c;
  (void)rel;
  n_published++;
  zv_ccsds_packet_t p;
  TEST_ASSERT_EQUAL_INT(ZV_CCSDS_OK, zv_ccsds_decode(d, len, &p));
  if (topic != ZV_TOPIC_TC_ACK) return;
  zvezda_v1_Envelope e = zvezda_v1_Envelope_init_zero;
  pb_istream_t is = pb_istream_from_buffer(p.payload, p.payload_len);
  TEST_ASSERT_TRUE(pb_decode(&is, zvezda_v1_Envelope_fields, &e));
  strcpy(last_stage, e.payload.tc_report.stage);
}
static uint64_t cap_now(void *c) {
  (void)c;
  return now;
}

static uint32_t tc_seq;

static void send_tc(zvezda_v1_Envelope *e, uint16_t apid) {
  uint8_t body[300], pkt[320];
  e->seq = ++tc_seq;
  pb_ostream_t os = pb_ostream_from_buffer(body, sizeof body);
  TEST_ASSERT_TRUE(pb_encode(&os, zvezda_v1_Envelope_fields, e));
  int n = zv_ccsds_encode(pkt, sizeof pkt, apid, 0, now, body, os.bytes_written, ZV_CCSDS_TC);
  zv_app_on_tc(&app, pkt, (size_t)n, now);
}

static void send_load(const char *group, double w) {
  zvezda_v1_Envelope e = zvezda_v1_Envelope_init_zero;
  e.which_payload = zvezda_v1_Envelope_load_cmd_tag;
  strcpy(e.payload.load_cmd.group, group);
  e.payload.load_cmd.power_w = w;
  send_tc(&e, 0x050);
}

static void send_param(const char *key, double v) {
  zvezda_v1_Envelope e = zvezda_v1_Envelope_init_zero;
  e.which_payload = zvezda_v1_Envelope_housekeeping_tag;
  e.payload.housekeeping.params_count = 1;
  strcpy(e.payload.housekeeping.params[0].key, key);
  e.payload.housekeeping.params[0].value = v;
  send_tc(&e, 0x030);
}

/* one second of healthy readings */
static void run_second(float temp, bool heartbeat, bool probes) {
  static int k;
  k++;
  now += 1000000;
  if (heartbeat) send_param("ground_heartbeat", 1);
  for (unsigned i = 0; probes && i < ZV_HW_N_PROBES; i++)
    zv_app_on_probe(&app, i, temp + 0.0625f * (float)(k % 2), now);
  zv_app_health_t h = {-50, 100000};
  zv_app_tick(&app, now, &h);
}

static void boot(void) {
  const zv_app_io_t io = {cap_publish, cap_now, NULL};
  now = 1000000;
  zv_app_init(&app, &io);
  TEST_ASSERT_LESS_OR_EQUAL_UINT32(sizeof app.sup_mem.bytes, zv_sizeof());
  TEST_ASSERT_EQUAL_INT(0, zv_app_start(&app, now, true));
  TEST_ASSERT_EQUAL_INT(ZV_NOMINAL, zv_mode((zv_supervisor_t *)(void *)app.sup_mem.bytes));
  run_second(22.0f, true, true);
}

static float heater(void) { return zv_app_heater_w(&app, now); }

static void heat_2w(void) {
  zv_app_set_arm(&app, true, now);
  send_load("heater_1", 2.0);
  TEST_ASSERT_EQUAL_STRING("COMPLETED", last_stage);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, heater());
}

static void test_heater_off_until_commanded(void) {
  const zv_app_io_t io = {cap_publish, cap_now, NULL};
  zv_app_init(&app, &io);
  zv_app_set_arm(&app, true, 0);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, zv_app_heater_w(&app, 0)); /* supervisor not started */
  boot();
  zv_app_set_arm(&app, true, now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
}

static void test_arm_switch(void) {
  boot();
  send_load("heater_1", 2.0);
  TEST_ASSERT_EQUAL_STRING("REJECTED", last_stage);
  heat_2w();
  zv_app_set_arm(&app, false, now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
  zv_app_set_arm(&app, true, now);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater()); /* re-arming never resumes heating */
}

static void test_bad_loads_rejected(void) {
  boot();
  zv_app_set_arm(&app, true, now);
  send_load("heater_1", 50.0);
  TEST_ASSERT_EQUAL_STRING("REJECTED", last_stage);
  send_load("nope", 1.0);
  TEST_ASSERT_EQUAL_STRING("REJECTED", last_stage);
  send_load("heater_1", NAN);
  TEST_ASSERT_EQUAL_STRING("REJECTED", last_stage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
}

static void test_host_loss_stops_heater(void) {
  boot();
  heat_2w();
  for (int i = 0; i < 4; i++) run_second(22.0f, true, true);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, heater());
  for (int i = 0; i < 7; i++) run_second(22.0f, false, true);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
}

static void test_stale_probes_stop_heater(void) {
  boot();
  heat_2w();
  for (int i = 0; i < 4; i++) run_second(22.0f, true, false);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
}

static zv_supervisor_t *sv(void) { return (zv_supervisor_t *)(void *)app.sup_mem.bytes; }

static void fail_panel(int cycles) {
  for (int k = 0; k < cycles; k++) {
    now += 1000000;
    for (unsigned i = 0; i < ZV_HW_N_PROBES; i++)
      zv_app_on_probe(&app, i, zv_hw_probes[i].node == 8 /* panel_pz */ ? NAN : 22.0f, now);
  }
}

static void test_transient_probe_failure_is_not_latched(void) {
  boot();
  heat_2w();
  fail_panel(ZV_HW_PROBE_FAIL_CYCLES - 1);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater()); /* gated while the reading is missing */
  TEST_ASSERT_FALSE(zv_is_blind(sv(), 8));
  TEST_ASSERT_EQUAL_INT(ZV_NOMINAL, zv_mode(sv()));
  run_second(22.0f, true, true);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, heater()); /* and back without MODE_RECOVER */
  fail_panel(ZV_HW_PROBE_FAIL_CYCLES - 1); /* the count restarted */
  TEST_ASSERT_FALSE(zv_is_blind(sv(), 8));
}

static void test_persistent_probe_failure_isolates(void) {
  boot();
  heat_2w();
  fail_panel(ZV_HW_PROBE_FAIL_CYCLES);
  TEST_ASSERT_TRUE(zv_is_blind(sv(), 8));
  run_second(22.0f, true, true);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, zv_commanded_w(sv(), ZV_HW_HEATER_GROUP));
}

static float scripted(void *ctx) {
  const float **p = ctx;
  return *(*p)++;
}

static void test_probe_read_retries_once(void) {
  const float ok[] = {NAN, 21.5f}, bad[] = {NAN, NAN, 21.5f};
  const float *p = ok;
  unsigned failed = 0;
  TEST_ASSERT_EQUAL_FLOAT(21.5f, zv_probe_read(scripted, &p, &failed));
  TEST_ASSERT_EQUAL_UINT(1, failed);
  p = bad;
  TEST_ASSERT_TRUE(isnan(zv_probe_read(scripted, &p, &failed)));
  TEST_ASSERT_EQUAL_UINT(3, failed);
  TEST_ASSERT_TRUE(p == bad + 2);
}

static void test_overtemperature_stops_heater_and_recover(void) {
  boot();
  heat_2w();
  run_second(30.0f, true, true); /* all nodes: fine */
  now += 1000000;
  for (unsigned i = 0; i < ZV_HW_N_PROBES; i++)
    zv_app_on_probe(&app, i, zv_hw_probes[i].node == 8 /* panel_pz */ ? 39.0f : 30.0f, now);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, heater());
  for (int i = 0; i < 7; i++) run_second(30.0f + 9.0f * (float)(i + 1), true, true);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater()); /* red limits exceeded */
  send_load("heater_1", 1.0);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
  send_param("mode_recover", 1);
  TEST_ASSERT_EQUAL_STRING("REJECTED", last_stage);
}

static void test_retransmitted_tc_runs_once(void) {
  boot();
  zv_app_set_arm(&app, true, now);
  zvezda_v1_Envelope e = zvezda_v1_Envelope_init_zero;
  e.which_payload = zvezda_v1_Envelope_load_cmd_tag;
  strcpy(e.payload.load_cmd.group, "heater_1");
  e.payload.load_cmd.power_w = 1.0;
  send_tc(&e, 0x050);
  int before = n_published;
  tc_seq--; /* identical packet again (MQTT QoS 1 duplicate) */
  send_tc(&e, 0x050);
  TEST_ASSERT_EQUAL_INT(before, n_published);
}

/* Power-up: heater off, start-up loads at nominal; 5 W clamp = 69 % duty at 12 V / 20 ohm. */
static void test_power_up_state_and_heater_scale(void) {
  boot();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, zv_commanded_w(sv(), ZV_HW_HEATER_GROUP));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, heater());
  TEST_ASSERT_EQUAL_FLOAT(1.5f, zv_commanded_w(sv(), zv_group_index(sv(), "payload")));
  TEST_ASSERT_EQUAL_FLOAT(2.0f, zv_commanded_w(sv(), zv_group_index(sv(), "bus_5v")));
  TEST_ASSERT_EQUAL_FLOAT(7.2f, ZV_HW_HEATER_FULL_W);
  TEST_ASSERT_EQUAL_UINT32(711, zv_heater_duty(5.0f, ZV_HW_HEATER_FULL_W, ZV_HW_HEATER_MAX_W, 1024));
  TEST_ASSERT_EQUAL_UINT32(711, zv_heater_duty(7.0f, ZV_HW_HEATER_FULL_W, ZV_HW_HEATER_MAX_W, 1024));
}

/* SAFE leaves the unswitchable 5 V loads alone: their 2.06 W is not an overcurrent. */
static void test_safe_no_false_5v_overcurrent(void) {
  unsigned ina5 = 0;
  uint8_t g5 = zv_group_index(sv(), "bus_5v");
  boot();
  while (ina5 < ZV_HW_N_INA && zv_hw_ina[ina5].group != g5) ina5++;
  TEST_ASSERT_LESS_THAN_UINT(ZV_HW_N_INA, ina5);
  for (int i = 0; i < 7; i++) run_second(22.0f, false, true); /* host lost -> SAFE */
  TEST_ASSERT_EQUAL_INT(ZV_SAFE, zv_mode(sv()));
  for (int i = 0; i < 6; i++) {
    run_second(22.0f, false, true);
    zv_app_on_power(&app, ina5, 5.0f, 0.412f, now);
  }
  TEST_ASSERT_FALSE(zv_is_faulted(sv(), g5));
  TEST_ASSERT_EQUAL_FLOAT(2.0f, zv_commanded_w(sv(), g5));
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_crc16_check_value);
  RUN_TEST(test_ccsds_round_trip_and_errors);
  RUN_TEST(test_ds18b20);
  RUN_TEST(test_onewire_search_finds_all);
  RUN_TEST(test_ina226_and_duty);
  RUN_TEST(test_heater_off_until_commanded);
  RUN_TEST(test_arm_switch);
  RUN_TEST(test_bad_loads_rejected);
  RUN_TEST(test_host_loss_stops_heater);
  RUN_TEST(test_stale_probes_stop_heater);
  RUN_TEST(test_transient_probe_failure_is_not_latched);
  RUN_TEST(test_persistent_probe_failure_isolates);
  RUN_TEST(test_probe_read_retries_once);
  RUN_TEST(test_overtemperature_stops_heater_and_recover);
  RUN_TEST(test_retransmitted_tc_runs_once);
  RUN_TEST(test_power_up_state_and_heater_scale);
  RUN_TEST(test_safe_no_false_5v_overcurrent);
  return UNITY_END();
}
