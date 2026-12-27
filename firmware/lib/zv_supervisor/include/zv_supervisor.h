/*
 * ZVEZDA firmware supervisor — portable C99, no heap, no OS calls.
 *
 * This is the onboard FDIR L1/L2 logic that runs on the ESP32 (and later the
 * FPGA soft logic). It must make the SAME decisions as the Python reference
 * core/zvezda/fdir/supervisor.py for the same ordered input stream
 * (checked by core/tests/test_fw_equivalence.py via ctypes).
 *
 * Time: uint64 microseconds of message time. Never read a clock inside.
 * Config is loaded once from a generated header (zv_config_gen.h) built from
 * config/fdir/*.yaml + config/thermal/lab_rig.yaml by tools/gen_fw_config.py.
 */
#ifndef ZV_SUPERVISOR_H
#define ZV_SUPERVISOR_H
#include <stdbool.h>
#include <stdint.h>

#define ZV_MAX_NODES   16
#define ZV_MAX_SOURCES 4   /* per node */
#define ZV_MAX_GROUPS  8
#define ZV_MAX_OUT     16  /* max outputs per call */

typedef enum { ZV_BOOT, ZV_NOMINAL, ZV_DEGRADED, ZV_SAFE, ZV_SURVIVAL } zv_mode_t;

typedef enum {
  ZV_OUT_LOAD_CMD,     /* group, value = commanded W */
  ZV_OUT_EVENT,        /* code, node/group, value, limit */
  ZV_OUT_MODE_CHANGE   /* from, to, code = reason */
} zv_out_kind_t;

typedef enum {
  ZV_EV_LIMIT_YELLOW, ZV_EV_LIMIT_RED, ZV_EV_LOAD_SHED, ZV_EV_ISOLATE,
  ZV_EV_HOST_LOST, ZV_EV_OVERCURRENT, ZV_EV_CMD_BLOCKED, ZV_EV_CRITICAL,
  ZV_EV_SELF_TEST
} zv_event_code_t;

typedef struct {
  zv_out_kind_t kind;
  zv_event_code_t code;   /* for EVENT / MODE_CHANGE reason */
  uint8_t node;           /* node index or 0xFF */
  uint8_t source;         /* source index or 0xFF */
  uint8_t group;          /* group index or 0xFF */
  uint8_t level;          /* 1 = L1, 2 = L2 */
  zv_mode_t from_mode, to_mode;
  float value, limit;
  uint64_t t_us;
} zv_out_t;

typedef struct {
  zv_out_t items[ZV_MAX_OUT];
  uint8_t n;
} zv_outbuf_t;

typedef struct zv_supervisor zv_supervisor_t; /* opaque; size via zv_sizeof() */

uint32_t zv_sizeof(void);
/* Initialise from the generated config. Returns 0 on success. */
int  zv_init(zv_supervisor_t *s, uint64_t t_us, bool self_test_ok, zv_outbuf_t *out);

/* Inputs (each may append outputs). */
void zv_on_thermal(zv_supervisor_t *s, uint8_t node, uint8_t source, float temp_c, uint64_t t_us, zv_outbuf_t *out);
void zv_on_power(zv_supervisor_t *s, uint8_t group, float power_w, uint64_t t_us, zv_outbuf_t *out);
void zv_on_heartbeat(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out);
/* Ground/TC load request; authorised = came through TC arm/execute. Returns true if accepted unchanged. */
bool zv_request_load(zv_supervisor_t *s, uint8_t group, float power_w, bool authorised, uint64_t t_us, zv_outbuf_t *out);
/* Ground MODE_RECOVER. Returns 0 if accepted, else a blocker code (>0). */
int  zv_recover(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out);
void zv_tick(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out);

/* Queries */
zv_mode_t zv_mode(const zv_supervisor_t *s);
float     zv_commanded_w(const zv_supervisor_t *s, uint8_t group);
bool      zv_is_blind(const zv_supervisor_t *s, uint8_t node);

#endif
