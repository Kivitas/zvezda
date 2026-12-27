/* Host unit tests of zv_ccsds (no framework): ctest runs this; exit code 0 = pass. */
#include <stdio.h>
#include <string.h>

#include "zv_ccsds.h"

static int failures;
#define CHECK(x)                                            \
  do {                                                      \
    if (!(x)) {                                             \
      fprintf(stderr, "line %d: %s\n", __LINE__, #x);       \
      failures++;                                           \
    }                                                       \
  } while (0)

int main(void) {
  static uint8_t buf[65542], payload[65526];
  zv_ccsds_packet_t p;
  CHECK(zv_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
  for (size_t i = 0; i < sizeof payload; i++) payload[i] = (uint8_t)(i * 7);
  const size_t sizes[] = {0, 1, 255, 256, 4096, ZV_CCSDS_MAX_PAYLOAD};
  for (size_t i = 0; i < sizeof sizes / sizeof sizes[0]; i++) {
    int n = zv_ccsds_encode(buf, sizeof buf, 0x7FF, 1, UINT64_MAX, payload, sizes[i], ZV_CCSDS_TM);
    CHECK(n == (int)(sizes[i] + ZV_CCSDS_OVERHEAD));
    CHECK(zv_ccsds_decode(buf, (size_t)n, &p) == ZV_CCSDS_OK);
    CHECK(p.apid == 0x7FF && p.seq == 1 && p.t_us == UINT64_MAX && p.payload_len == sizes[i]);
    CHECK(memcmp(p.payload, payload, sizes[i]) == 0);
  }
  CHECK(zv_ccsds_encode(buf, sizeof buf, 1, 0, 0, payload, ZV_CCSDS_MAX_PAYLOAD + 1, 0) ==
        ZV_CCSDS_E_LENGTH);
  CHECK(zv_ccsds_encode(buf, sizeof buf, 1, 0x4000, 0, payload, 1, 0) == ZV_CCSDS_E_ARG);
  CHECK(zv_ccsds_encode(buf, sizeof buf, 1, 0, 0, payload, 1, 2) == ZV_CCSDS_E_ARG);
  int n = zv_ccsds_encode(buf, sizeof buf, 1, 0, 0, payload, 4, ZV_CCSDS_TC);
  CHECK(zv_ccsds_decode(buf, 5, &p) == ZV_CCSDS_E_LENGTH);
  buf[0] |= 0x20;
  CHECK(zv_ccsds_decode(buf, (size_t)n, &p) == ZV_CCSDS_E_VERSION);
  if (failures) return 1;
  puts("zv_ccsds: all checks passed");
  return 0;
}
