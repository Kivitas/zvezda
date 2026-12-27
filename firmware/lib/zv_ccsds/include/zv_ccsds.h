/*
 * CCSDS Space Packet encode/decode, portable C99, no heap.
 * Byte-identical to core/zvezda/ccsds/packet.py:
 *   6-byte primary header | 8-byte big-endian time in us | payload | CRC-16/CCITT-FALSE
 */
#ifndef ZV_CCSDS_H
#define ZV_CCSDS_H
#include <stddef.h>
#include <stdint.h>

#define ZV_CCSDS_TM 0
#define ZV_CCSDS_TC 1
#define ZV_CCSDS_HEADER_LEN 6u
#define ZV_CCSDS_TIME_LEN 8u
#define ZV_CCSDS_CRC_LEN 2u
#define ZV_CCSDS_OVERHEAD (ZV_CCSDS_HEADER_LEN + ZV_CCSDS_TIME_LEN + ZV_CCSDS_CRC_LEN)
/* Largest payload the 16-bit length word can describe. */
#define ZV_CCSDS_MAX_PAYLOAD (65536u - ZV_CCSDS_TIME_LEN - ZV_CCSDS_CRC_LEN)

typedef enum {
  ZV_CCSDS_OK = 0,
  ZV_CCSDS_E_ARG = -1,     /* APID, sequence count or type out of range */
  ZV_CCSDS_E_LENGTH = -2,  /* size limit exceeded, or length disagrees with header */
  ZV_CCSDS_E_VERSION = -3,
  ZV_CCSDS_E_CRC = -4,
  ZV_CCSDS_E_NO_TIME = -5  /* secondary header flag not set */
} zv_ccsds_err_t;

typedef struct {
  uint16_t apid;
  uint16_t seq;
  uint8_t packet_type;
  uint8_t seq_flags;
  uint64_t t_us;
  const uint8_t *payload; /* points into the decoded buffer */
  size_t payload_len;
} zv_ccsds_packet_t;

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR. */
uint16_t zv_crc16(const uint8_t *data, size_t len);

/* Build one unsegmented packet in out. Returns the packet length (> 0) or a zv_ccsds_err_t.
 * payload may already live at out + 14 (in-place encoding). */
int zv_ccsds_encode(uint8_t *out, size_t cap, uint16_t apid, uint16_t seq, uint64_t t_us,
                    const uint8_t *payload, size_t payload_len, int packet_type);

/* Decode exactly one packet. Returns ZV_CCSDS_OK or a zv_ccsds_err_t. */
int zv_ccsds_decode(const uint8_t *data, size_t len, zv_ccsds_packet_t *out);

#endif
