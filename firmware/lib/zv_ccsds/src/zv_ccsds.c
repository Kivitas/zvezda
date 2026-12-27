#include "zv_ccsds.h"

#include <string.h>

uint16_t zv_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void put_be16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v >> 8);
  p[1] = (uint8_t)v;
}

static uint16_t get_be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }

int zv_ccsds_encode(uint8_t *out, size_t cap, uint16_t apid, uint16_t seq, uint64_t t_us,
                    const uint8_t *payload, size_t payload_len, int packet_type) {
  if (apid > 0x7FF || seq > 0x3FFF || (packet_type != ZV_CCSDS_TM && packet_type != ZV_CCSDS_TC)) {
    return ZV_CCSDS_E_ARG;
  }
  if (payload_len > ZV_CCSDS_MAX_PAYLOAD || cap < payload_len + ZV_CCSDS_OVERHEAD) {
    return ZV_CCSDS_E_LENGTH;
  }
  uint8_t *body = out + ZV_CCSDS_HEADER_LEN + ZV_CCSDS_TIME_LEN;
  if (payload_len && payload != body) {
    memmove(body, payload, payload_len);
  }
  put_be16(out, (uint16_t)((packet_type << 12) | (1 << 11) | apid));
  put_be16(out + 2, (uint16_t)((3u << 14) | seq));
  put_be16(out + 4, (uint16_t)(ZV_CCSDS_TIME_LEN + payload_len + ZV_CCSDS_CRC_LEN - 1));
  for (unsigned i = 0; i < ZV_CCSDS_TIME_LEN; i++) {
    out[ZV_CCSDS_HEADER_LEN + i] = (uint8_t)(t_us >> (56 - 8 * i));
  }
  size_t n = ZV_CCSDS_HEADER_LEN + ZV_CCSDS_TIME_LEN + payload_len;
  put_be16(out + n, zv_crc16(out, n));
  return (int)(n + ZV_CCSDS_CRC_LEN);
}

int zv_ccsds_decode(const uint8_t *data, size_t len, zv_ccsds_packet_t *out) {
  if (len < ZV_CCSDS_HEADER_LEN) {
    return ZV_CCSDS_E_LENGTH;
  }
  uint16_t word0 = get_be16(data), word1 = get_be16(data + 2);
  size_t field = (size_t)get_be16(data + 4) + 1;
  if (word0 >> 13) {
    return ZV_CCSDS_E_VERSION;
  }
  if (len != ZV_CCSDS_HEADER_LEN + field || field < ZV_CCSDS_TIME_LEN + ZV_CCSDS_CRC_LEN) {
    return ZV_CCSDS_E_LENGTH;
  }
  if (zv_crc16(data, len - ZV_CCSDS_CRC_LEN) != get_be16(data + len - ZV_CCSDS_CRC_LEN)) {
    return ZV_CCSDS_E_CRC;
  }
  if (!(word0 & 0x0800)) {
    return ZV_CCSDS_E_NO_TIME;
  }
  out->apid = word0 & 0x7FF;
  out->seq = word1 & 0x3FFF;
  out->packet_type = (word0 >> 12) & 1;
  out->seq_flags = (uint8_t)(word1 >> 14);
  out->t_us = 0;
  for (unsigned i = 0; i < ZV_CCSDS_TIME_LEN; i++) {
    out->t_us = (out->t_us << 8) | data[ZV_CCSDS_HEADER_LEN + i];
  }
  out->payload = data + ZV_CCSDS_HEADER_LEN + ZV_CCSDS_TIME_LEN;
  out->payload_len = len - ZV_CCSDS_OVERHEAD;
  return ZV_CCSDS_OK;
}
