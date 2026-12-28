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
 * config/fdir/{supervisor,modes}.yaml + config/thermal/lab_rig.yaml by tools/gen_fw_config.py.
 *
 * Not reentrant and not ISR-safe: call every function from one task/thread
 * (it uses double arithmetic, see zv_real_t). See README.md for the design.
 */
#ifndef ZV_SUPERVISOR_H
#define ZV_SUPERVISOR_H
#include <stdbool.h>
#include <stdint.h>

#ifndef ZV_MAX_NODES
#define ZV_MAX_NODES   16  /* <= 16: node sets are uint16_t bitmasks */
#endif
#ifndef ZV_MAX_SOURCES
#define ZV_MAX_SOURCES 4   /* per node */
#endif
#ifndef ZV_MAX_GROUPS
#define ZV_MAX_GROUPS  8   /* <= 8: group sets are uint8_t bitmasks */
#endif
#ifndef ZV_MAX_OUT
/* Max outputs per buffer. Worst case of one call is 6 + 4 * n_groups (host lost in
 * the tick, then yellow + red + critical on one sample: 22 for 4 groups), so 32 covers
 * up to 6 groups. Overflow is counted in zv_outbuf_t.dropped. See README.md. */
#define ZV_MAX_OUT     32
#endif

typedef enum { ZV_BOOT, ZV_NOMINAL, ZV_DEGRADED, ZV_SAFE, ZV_SURVIVAL } zv_mode_t;

typedef enum {
  ZV_OUT_LOAD_CMD,     /* group, value = commanded W */
  ZV_OUT_EVENT,        /* code, node/group, value, limit */
  ZV_OUT_MODE_CHANGE   /* from, to, code = reason */
} zv_out_kind_t;

typedef enum {
  ZV_EV_LIMIT_YELLOW, ZV_EV_LIMIT_RED, ZV_EV_LOAD_SHED, ZV_EV_ISOLATE,
  ZV_EV_HOST_LOST, ZV_EV_OVERCURRENT, ZV_EV_CMD_BLOCKED, ZV_EV_CRITICAL,
  ZV_EV_SELF_TEST,
  ZV_EV_RECOVER        /* extension: MODE_CHANGE reason "ground MODE_RECOVER" (never an EVENT) */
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
  /* --- extension (appended; older code may ignore these) --- */
  uint8_t action;         /* zv_action_t (EVENT only) */
  uint8_t severity;       /* zv_severity_t (EVENT only) */
  uint8_t detail;         /* ISOLATE: zv_cause_t; CMD_BLOCKED: zv_block_t; else 0 */
} zv_out_t;

typedef struct {
  zv_out_t items[ZV_MAX_OUT];
  uint8_t n;
  uint8_t dropped;        /* extension: outputs lost because items[] was full (saturates) */
} zv_outbuf_t;

typedef struct zv_supervisor zv_supervisor_t; /* opaque; size via zv_sizeof() */

uint32_t zv_sizeof(void);
/* Initialise from the generated config. Returns 0 on success.
 * t_us is the first message time: it starts the host watchdog
 * (heartbeat.require_from_boot) and runs the BOOT self-test (self_test.auto),
 * exactly as the first input of the Python Supervisor does. */
int  zv_init(zv_supervisor_t *s, uint64_t t_us, bool self_test_ok, zv_outbuf_t *out);

/* Inputs (each may append outputs). Every input first advances message time
 * (never backwards) and runs the host watchdog, like Supervisor.process(). */
void zv_on_thermal(zv_supervisor_t *s, uint8_t node, uint8_t source, float temp_c, uint64_t t_us, zv_outbuf_t *out);
void zv_on_power(zv_supervisor_t *s, uint8_t group, float power_w, uint64_t t_us, zv_outbuf_t *out);
void zv_on_heartbeat(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out);
/* Ground/TC load request; authorised = came through TC arm/execute. Returns true if accepted unchanged. */
bool zv_request_load(zv_supervisor_t *s, uint8_t group, float power_w, bool authorised, uint64_t t_us, zv_outbuf_t *out);
/* Ground MODE_RECOVER. Returns 0 if accepted, else a blocker code (>0, zv_recover_t). */
int  zv_recover(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out);
void zv_tick(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out);

/* Queries */
zv_mode_t zv_mode(const zv_supervisor_t *s);
float     zv_commanded_w(const zv_supervisor_t *s, uint8_t group);
bool      zv_is_blind(const zv_supervisor_t *s, uint8_t node);

/* ======================================================================
 * Extensions (backward compatible: everything above is unchanged).
 * ====================================================================== */

/* Internal arithmetic type: IEEE double, as in the Python reference, so that every
 * comparison gives the same answer (inputs arrive as float and are widened exactly).
 * On the ESP32-S3 double is software-emulated; at 1-10 Hz inputs that is negligible. */
typedef double zv_real_t;

typedef enum {   /* zv_out_t.action: Event.data["action"] of the reference */
  ZV_ACT_NONE, ZV_ACT_WARN, ZV_ACT_SHED, ZV_ACT_SAFE, ZV_ACT_SURVIVAL,
  ZV_ACT_ISOLATE, ZV_ACT_BLOCKED, ZV_ACT_CLAMPED, ZV_ACT_REJECTED
} zv_action_t;

typedef enum {   /* zv_out_t.severity: messages.Severity */
  ZV_SEV_INFO, ZV_SEV_LOW, ZV_SEV_MEDIUM, ZV_SEV_HIGH, ZV_SEV_CRITICAL
} zv_severity_t;

typedef enum {   /* why a thermal source was isolated (zv_out_t.detail of ISOLATE) */
  ZV_CAUSE_NONE = 0, ZV_CAUSE_NONFINITE = 1, ZV_CAUSE_RANGE = 2, ZV_CAUSE_RATE = 3,
  ZV_CAUSE_STUCK = 4,
  ZV_CAUSE_EXTERNAL = 0x10   /* OR-ed with RANGE/RATE/STUCK: ground (advisory) L0 event */
} zv_cause_t;

typedef enum {   /* why a load request was refused (zv_out_t.detail of CMD_BLOCKED) */
  ZV_BLOCK_NONE = 0,       /* mode cap (or invalid request: action REJECTED) */
  ZV_BLOCK_FAULTED = 1,    /* group switched off after an overcurrent */
  ZV_BLOCK_HOT = 2,        /* a node it heats is at/above red */
  ZV_BLOCK_BLIND = 3,      /* a node it heats has no trusted source */
  ZV_BLOCK_MAX_LOAD = 4,   /* raw request above commands.max_load_w */
  ZV_BLOCK_HEATER = 5,     /* raw heater increase */
  ZV_BLOCK_HAZARD = 6      /* raw request above nominal * hazard_load_factor */
} zv_block_t;

typedef enum {   /* zv_recover() return codes */
  ZV_RECOVER_OK = 0,
  ZV_RECOVER_ILLEGAL = 1,  /* not legal from this mode (already NOMINAL) */
  ZV_RECOVER_BREACH = 2,   /* a node above red or an overcurrent is active */
  ZV_RECOVER_BOOT = 3      /* self-test not complete */
} zv_recover_t;

/* Configuration (filled by ZV_CFG_INIT from the generated zv_config_gen.h). */
typedef struct {
  const char *name;
  uint8_t n_nodes, n_groups, n_sources;
  const char *node_names[ZV_MAX_NODES];
  const char *group_names[ZV_MAX_GROUPS];
  const char *source_names[ZV_MAX_SOURCES]; /* patterns: "{node}" = node id */
  zv_real_t red_c[ZV_MAX_NODES];
  zv_real_t yellow_c[ZV_MAX_NODES];
  zv_real_t critical_c[ZV_MAX_NODES];
  uint16_t safe_nodes_mask;                 /* isolation.safe_nodes */
  zv_real_t nominal_w[ZV_MAX_GROUPS];
  uint16_t group_heats[ZV_MAX_GROUPS];      /* nodes each group dissipates into */
  uint8_t protected_mask;                   /* power.protected_groups */
  uint8_t heater_mask;                      /* commands.heater_groups */
  uint8_t cap_limited[5];                   /* per mode: groups with a finite cap */
  zv_real_t cap_w[5][ZV_MAX_GROUPS];
  zv_real_t hysteresis_c, persist_s;
  zv_real_t range_lo_c, range_hi_c, max_rate_c_per_s, stuck_s, stuck_eps_c;
  uint32_t stuck_min_samples;
  zv_real_t power_margin_w, power_persist_s;
  zv_real_t hb_timeout_s;
  bool hb_require_from_boot, self_test_auto, accept_external_l0;
  uint8_t external_cause_mask;              /* bit (1 << zv_cause_t) accepted from ground */
  zv_real_t cmd_max_load_w, cmd_hazard_factor;
  uint8_t fixed_mask;                       /* switchable: false (non-switchable groups) */
} zv_config_t;

extern const zv_config_t zv_config_default;

/* The library's own statically allocated instance (no heap needed). */
zv_supervisor_t *zv_static_instance(void);
/* zv_init with an explicit config (must outlive s). Returns -1 if it exceeds ZV_MAX_*. */
int  zv_init_cfg(zv_supervisor_t *s, const zv_config_t *cfg, uint64_t t_us, bool self_test_ok,
                 zv_outbuf_t *out);
void zv_outbuf_clear(zv_outbuf_t *out);
uint32_t zv_sizeof_outbuf(void);   /* for FFI bindings (ctypes) to check their layout */

/* BOOT self-test result, for self_test.auto = false (no-op outside BOOT). */
void zv_run_self_test(zv_supervisor_t *s, bool ok, uint64_t t_us, zv_outbuf_t *out);
/* Ground (advisory) L0 event: cause = ZV_CAUSE_RANGE/RATE/STUCK.
 * source = slot, or 0xFF for the whole node (node goes blind). */
void zv_on_external_l0(zv_supervisor_t *s, uint8_t node, uint8_t source, zv_cause_t cause,
                       uint64_t t_us, zv_outbuf_t *out);
/* Ground (advisory) L0 event on power channel "power.<group>" (L1 isolation only). */
void zv_on_external_l0_group(zv_supervisor_t *s, uint8_t group, zv_cause_t cause, uint64_t t_us,
                             zv_outbuf_t *out);

zv_real_t zv_commanded_exact(const zv_supervisor_t *s, uint8_t group);
bool      zv_host_lost(const zv_supervisor_t *s);
bool      zv_is_isolated(const zv_supervisor_t *s, uint8_t node, uint8_t source);
bool      zv_is_faulted(const zv_supervisor_t *s, uint8_t group);
bool      zv_is_hot(const zv_supervisor_t *s, uint8_t node);
uint64_t  zv_time_us(const zv_supervisor_t *s);
const zv_config_t *zv_config(const zv_supervisor_t *s);

/* Names for logging (NULL if out of range). */
const char *zv_mode_name(zv_mode_t m);
const char *zv_event_name(zv_event_code_t c);      /* "FDIR_LIMIT_RED", ... */
const char *zv_node_name(const zv_supervisor_t *s, uint8_t node);
const char *zv_group_name(const zv_supervisor_t *s, uint8_t group);
const char *zv_source_name(const zv_supervisor_t *s, uint8_t source);
/* Index of a node / group by id, or 0xFF. */
uint8_t zv_node_index(const zv_supervisor_t *s, const char *name);
uint8_t zv_group_index(const zv_supervisor_t *s, const char *name);

#endif
