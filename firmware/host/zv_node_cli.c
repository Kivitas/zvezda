/*
 * The node application core (zv_app + supervisor) as a host process, for tests.
 * Commands on stdin, one per line; times in us:
 *   start <t> <self_test_ok> | probe <i> <temp|nan> <t> | power <i> <volts> <amps> <t>
 *   arm <0|1> <t> | tc <hex> <t> | tick <t> | heater <t>
 * Output: "pub <tm|tc_ack|sync> <reliable> <hex>" per packet, "heater <watts>".
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "zv_app.h"

static uint64_t s_now;

static void publish(void *ctx, zv_topic_t topic, const uint8_t *d, size_t len, bool reliable) {
  static const char *const names[] = {"tm", "tc_ack", "sync"};
  (void)ctx;
  printf("pub %s %d ", names[topic], reliable ? 1 : 0);
  for (size_t i = 0; i < len; i++) printf("%02x", d[i]);
  putchar('\n');
}

static uint64_t now_us(void *ctx) {
  (void)ctx;
  return s_now;
}

static uint64_t num(void) {
  const char *s = strtok(NULL, " \n");
  return s ? strtoull(s, NULL, 10) : 0;
}

static float real(void) {
  const char *s = strtok(NULL, " \n");
  return s ? strtof(s, NULL) : 0.0f;
}

int main(void) {
  static zv_app_t app;
  static char line[4096];
  const zv_app_io_t io = {publish, now_us, NULL};
  zv_app_init(&app, &io);
  while (fgets(line, sizeof line, stdin)) {
    const char *cmd = strtok(line, " \n");
    if (!cmd) continue;
    if (!strcmp(cmd, "start")) {
      s_now = num();
      if (zv_app_start(&app, s_now, num() != 0)) return 1;
    } else if (!strcmp(cmd, "probe")) {
      unsigned i = (unsigned)num();
      float t = real();
      s_now = num();
      zv_app_on_probe(&app, i, t, s_now);
    } else if (!strcmp(cmd, "power")) {
      unsigned i = (unsigned)num();
      float v = real(), a = real();
      s_now = num();
      zv_app_on_power(&app, i, v, a, s_now);
    } else if (!strcmp(cmd, "arm")) {
      bool arm = num() != 0;
      s_now = num();
      zv_app_set_arm(&app, arm, s_now);
    } else if (!strcmp(cmd, "tc")) {
      const char *hex = strtok(NULL, " \n");
      s_now = num();
      static uint8_t buf[ZV_APP_TC_MAX];
      size_t n = 0;
      for (; hex && hex[0] && hex[1] && n < sizeof buf; hex += 2) {
        unsigned byte;
        if (sscanf(hex, "%2x", &byte) != 1) break;
        buf[n++] = (uint8_t)byte;
      }
      zv_app_on_tc(&app, buf, n, s_now);
    } else if (!strcmp(cmd, "tick")) {
      s_now = num();
      const zv_app_health_t h = {-42, 123456};
      zv_app_tick(&app, s_now, &h);
    } else if (!strcmp(cmd, "heater")) {
      s_now = num();
      printf("heater %.6f\n", (double)zv_app_heater_w(&app, s_now));
    }
    fflush(stdout);
  }
  return 0;
}
