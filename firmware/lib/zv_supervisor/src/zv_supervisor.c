/*
 * ZVEZDA onboard supervisor — C99 port of core/zvezda/fdir/supervisor.py.
 *
 * Every function below mirrors one method of the Python reference (named in its
 * comment) statement by statement, so that the same ordered inputs give the same
 * outputs in the same order. Python iterates load groups in sorted order; the
 * generator sorts group indexes the same way, so "for g in 0..n_groups" matches.
 * Sets of the reference are flags/bitmasks here. Arithmetic is done in zv_real_t
 * (double) with the same operations, so comparisons agree bit for bit.
 *
 * No heap, no clock, no OS, no recursion; all state is in struct zv_supervisor.
 */
#include "zv_supervisor.h"

#include <math.h>
#include <string.h>

#define NONE 0xFFu

typedef struct {          /* supervisor.py _SrcState + membership in _src / isolated */
  zv_real_t last_c;
  zv_real_t const_c;
  uint64_t last_us, red_since_us, crit_since_us, const_since_us;
  uint32_t const_n;
  bool has_last, has_red_since, has_crit_since, has_const;
  bool yellow, red, critical;
  bool seen;              /* source is a key of _src[node] */
  bool isolated;          /* "thermal.<node>@<source>" in isolated */
} zv_src_t;

typedef struct {          /* supervisor.py _PowerState */
  uint64_t over_since_us;
  bool has_over_since, tripped, over;
} zv_pwr_t;

struct zv_supervisor {
  const zv_config_t *cfg;
  zv_mode_t mode;
  bool started;           /* _t_us is not None */
  bool self_test_ok;
  bool has_hb;            /* _heartbeat_us is not None */
  bool host_lost;
  uint64_t t_us;
  uint64_t hb_us;
  zv_real_t commanded[ZV_MAX_GROUPS];
  uint8_t faulted_mask;   /* faulted_groups */
  uint8_t group_iso_mask; /* "power.<g>" in isolated */
  uint16_t blind_mask;    /* blind (== "thermal.<node>" in isolated) */
  zv_src_t src[ZV_MAX_NODES][ZV_MAX_SOURCES];
  zv_pwr_t pwr[ZV_MAX_GROUPS];
};

/* Compile-time checks (C99 has no _Static_assert). */
typedef char zv_assert_nodes[(ZV_MAX_NODES <= 16) ? 1 : -1];
typedef char zv_assert_groups[(ZV_MAX_GROUPS <= 8) ? 1 : -1];
typedef char zv_assert_out[(ZV_MAX_OUT <= 255) ? 1 : -1];

static zv_supervisor_t g_instance;

/* ------------------------------------------------------------------ helpers */
static bool zv_finite(zv_real_t v) { return isfinite(v) != 0; }
static double us_to_s(uint64_t d) { return (double)d / 1e6; }

static void push(zv_outbuf_t *out, const zv_out_t *o) {
  if (out == NULL) return;
  if (out->n < ZV_MAX_OUT) {
    out->items[out->n++] = *o;
  } else if (out->dropped < 0xFFu) {
    out->dropped++;
  }
}

static zv_out_t blank(zv_out_kind_t kind, uint64_t t) {
  zv_out_t o;
  memset(&o, 0, sizeof o);
  o.kind = kind;
  o.node = o.source = o.group = NONE;
  o.t_us = t;
  return o;
}

/* Modes.Emitter(LoadCommand(group, w)) */
static void emit_load(zv_outbuf_t *out, uint64_t t, uint8_t g, zv_real_t w) {
  zv_out_t o = blank(ZV_OUT_LOAD_CMD, t);
  o.group = g;
  o.value = (float)w;
  o.level = 2;
  push(out, &o);
}

/* Supervisor._event */
static void emit_event(zv_outbuf_t *out, uint64_t t, zv_event_code_t code, zv_severity_t sev,
                       zv_action_t act, uint8_t level, uint8_t node, uint8_t source, uint8_t group,
                       zv_real_t value, zv_real_t limit, uint8_t detail) {
  zv_out_t o = blank(ZV_OUT_EVENT, t);
  o.code = code;
  o.severity = (uint8_t)sev;
  o.action = (uint8_t)act;
  o.level = level;
  o.node = node;
  o.source = source;
  o.group = group;
  o.value = (float)value;
  o.limit = (float)limit;
  o.detail = detail;
  push(out, &o);
}

/* modes.LEGAL_TRANSITIONS */
static bool legal(zv_mode_t from, zv_mode_t to) {
  switch (from) {
    case ZV_BOOT: return to == ZV_NOMINAL || to == ZV_SURVIVAL;
    case ZV_NOMINAL: return to == ZV_DEGRADED || to == ZV_SAFE;
    case ZV_DEGRADED: return to == ZV_NOMINAL || to == ZV_SAFE;
    case ZV_SAFE: return to == ZV_NOMINAL || to == ZV_SURVIVAL;
    case ZV_SURVIVAL: return to == ZV_NOMINAL;
    default: return false;
  }
}

/* ModeMachine.transition. Callers only request legal transitions (as in the
 * reference, where an illegal one raises); an illegal one is refused here. */
static void transition(zv_supervisor_t *s, zv_mode_t to, zv_event_code_t reason, uint8_t node,
                       uint8_t group, uint64_t t, zv_outbuf_t *out) {
  zv_out_t o;
  if (!legal(s->mode, to)) return;
  o = blank(ZV_OUT_MODE_CHANGE, t);
  o.code = reason;
  o.from_mode = s->mode;
  o.to_mode = to;
  o.node = node;
  o.group = group;
  o.level = 2;
  s->mode = to;
  push(out, &o);
}

/* LoadPolicy.cap_w: returns true and *cap if the cap is finite. */
static bool cap_of(const zv_supervisor_t *s, zv_mode_t m, uint8_t g, zv_real_t *cap) {
  if ((s->cfg->cap_limited[m] >> g) & 1u) {
    *cap = s->cfg->cap_w[m][g];
    return true;
  }
  return false;
}

static bool valid(const zv_src_t *st) { return st->seen && !st->isolated; }

/* not self._valid(node) */
static bool any_valid(const zv_supervisor_t *s, uint8_t n) {
  uint8_t i;
  for (i = 0; i < s->cfg->n_sources; i++)
    if (valid(&s->src[n][i])) return true;
  return false;
}

/* node in hot_nodes() */
static bool node_hot(const zv_supervisor_t *s, uint8_t n) {
  uint8_t i;
  for (i = 0; i < s->cfg->n_sources; i++) {
    const zv_src_t *st = &s->src[n][i];
    if (valid(st) && (st->red || st->critical || (st->has_last && st->last_c >= s->cfg->red_c[n])))
      return true;
  }
  return false;
}

static uint16_t hot_mask(const zv_supervisor_t *s) {
  uint16_t m = 0;
  uint8_t n;
  for (n = 0; n < s->cfg->n_nodes; n++)
    if (node_hot(s, n)) m |= (uint16_t)(1u << n);
  return m;
}

/* bool(recover_blockers()) */
static bool breach_active(const zv_supervisor_t *s) {
  uint8_t g;
  if (hot_mask(s)) return true;
  for (g = 0; g < s->cfg->n_groups; g++)
    if (s->pwr[g].over) return true;
  return false;
}

/* bool(self.isolated) */
static bool any_isolated(const zv_supervisor_t *s) {
  uint8_t n, i;
  if (s->blind_mask || s->group_iso_mask) return true;
  for (n = 0; n < s->cfg->n_nodes; n++)
    for (i = 0; i < s->cfg->n_sources; i++)
      if (s->src[n][i].isolated) return true;
  return false;
}

/* ------------------------------------------------------------------ actions */
/* Supervisor._shed */
static void shed(zv_supervisor_t *s, uint64_t t, uint8_t g, zv_real_t w, zv_outbuf_t *out) {
  zv_real_t before = s->commanded[g];
  s->commanded[g] = w;
  emit_load(out, t, g, w);
  if (w < before)
    emit_event(out, t, ZV_EV_LOAD_SHED, ZV_SEV_MEDIUM, ZV_ACT_SHED, 2, NONE, NONE, g, before, w, 0);
}

/* Supervisor._apply_policy */
static void apply_policy(zv_supervisor_t *s, uint64_t t, zv_outbuf_t *out) {
  uint8_t g;
  for (g = 0; g < s->cfg->n_groups; g++) {
    zv_real_t cap;
    if (cap_of(s, s->mode, g, &cap)) {
      zv_real_t c = s->commanded[g];
      shed(s, t, g, (cap < c) ? cap : c, out);   /* Python min(c, cap) */
    }
  }
}

/* Supervisor._degrade */
static void degrade(zv_supervisor_t *s, uint64_t t, uint8_t node, uint8_t group, zv_outbuf_t *out) {
  if (s->mode != ZV_NOMINAL) return;
  transition(s, ZV_DEGRADED, ZV_EV_ISOLATE, node, group, t, out);
  apply_policy(s, t, out);
}

/* Supervisor._go_safe */
static void go_safe(zv_supervisor_t *s, uint64_t t, zv_event_code_t reason, uint8_t node, uint8_t group,
                    zv_outbuf_t *out) {
  if (s->mode != ZV_NOMINAL && s->mode != ZV_DEGRADED) return;
  transition(s, ZV_SAFE, reason, node, group, t, out);
  apply_policy(s, t, out);
}

/* Supervisor._go_survival */
static void go_survival(zv_supervisor_t *s, uint64_t t, uint8_t node, zv_outbuf_t *out) {
  if (s->mode == ZV_BOOT) {   /* BOOT -> SURVIVAL is legal; do not wait for the self-test */
    transition(s, ZV_SURVIVAL, ZV_EV_CRITICAL, node, NONE, t, out);
    apply_policy(s, t, out);
    return;
  }
  go_safe(s, t, ZV_EV_CRITICAL, node, NONE, out);
  if (s->mode != ZV_SAFE) return;
  transition(s, ZV_SURVIVAL, ZV_EV_CRITICAL, node, NONE, t, out);
  apply_policy(s, t, out);
}

/* Supervisor._go_blind */
static void go_blind(zv_supervisor_t *s, uint64_t t, uint8_t n, uint8_t source, uint8_t cause,
                     zv_outbuf_t *out) {
  const zv_config_t *c = s->cfg;
  uint8_t g;
  if ((s->blind_mask >> n) & 1u) return;
  s->blind_mask |= (uint16_t)(1u << n);
  if ((c->safe_nodes_mask >> n) & 1u) {
    emit_event(out, t, ZV_EV_ISOLATE, ZV_SEV_HIGH, ZV_ACT_SAFE, 1, n, source, NONE, 0.0, 0.0, cause);
    go_safe(s, t, ZV_EV_ISOLATE, n, NONE, out);
    return;
  }
  emit_event(out, t, ZV_EV_ISOLATE, ZV_SEV_MEDIUM, ZV_ACT_SHED, 1, n, source, NONE, 0.0, 0.0, cause);
  for (g = 0; g < c->n_groups; g++)   /* heating_groups(node), sorted, minus protected */
    if (((c->group_heats[g] >> n) & 1u) && !((c->protected_mask >> g) & 1u)) shed(s, t, g, 0.0, out);
  degrade(s, t, n, NONE, out);
}

/* Supervisor._isolate_source */
static void isolate_source(zv_supervisor_t *s, uint64_t t, uint8_t n, uint8_t i, uint8_t cause,
                           zv_outbuf_t *out) {
  zv_src_t *st = &s->src[n][i];
  if (st->isolated) return;
  st->isolated = true;
  st->has_red_since = st->has_crit_since = false;
  st->red = st->critical = st->yellow = false;
  if (!any_valid(s, n)) {
    go_blind(s, t, n, i, cause, out);
    return;
  }
  emit_event(out, t, ZV_EV_ISOLATE, ZV_SEV_MEDIUM, ZV_ACT_ISOLATE, 1, n, i, NONE, 0.0, 0.0, cause);
  degrade(s, t, n, NONE, out);
}

/* Supervisor.run_self_test */
static void run_self_test(zv_supervisor_t *s, bool ok, uint64_t t, zv_outbuf_t *out) {
  uint8_t n, i;
  if (s->mode != ZV_BOOT) return;
  transition(s, ok ? ZV_NOMINAL : ZV_SURVIVAL, ZV_EV_SELF_TEST, NONE, NONE, t, out);
  if (!ok) {
    apply_policy(s, t, out);
    return;
  }
  for (n = 0; n < s->cfg->n_nodes; n++)
    for (i = 0; i < s->cfg->n_sources; i++)
      if (valid(&s->src[n][i]) && s->src[n][i].critical) {
        go_survival(s, t, n, out);
        return;
      }
  if (s->host_lost || hot_mask(s) || (s->blind_mask & s->cfg->safe_nodes_mask)) {
    go_safe(s, t, ZV_EV_SELF_TEST, NONE, NONE, out);
  } else if (any_isolated(s)) {
    transition(s, ZV_DEGRADED, ZV_EV_ISOLATE, NONE, NONE, t, out);
    apply_policy(s, t, out);
  }
}

/* Supervisor.tick */
static void tick(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out) {
  const zv_config_t *c = s->cfg;
  bool first = !s->started;
  uint64_t t;
  if (first || t_us > s->t_us) s->t_us = t_us;
  s->started = true;
  t = s->t_us;
  if (first) {
    if (c->hb_require_from_boot) {
      s->hb_us = t;
      s->has_hb = true;
    }
    if (s->mode == ZV_BOOT) apply_policy(s, t, out);   /* power-up: BOOT caps, heaters off */
    if (c->self_test_auto) run_self_test(s, s->self_test_ok, t, out);
  }
  if (!s->host_lost && s->has_hb && (double)(t - s->hb_us) > c->hb_timeout_s * 1e6) {
    double age = us_to_s(t - s->hb_us);
    s->host_lost = true;
    emit_event(out, t, ZV_EV_HOST_LOST, ZV_SEV_HIGH, ZV_ACT_SAFE, 2, NONE, NONE, NONE, age,
               c->hb_timeout_s, 0);
    go_safe(s, t, ZV_EV_HOST_LOST, NONE, NONE, out);
  }
}

/* Supervisor._plausibility: returns a zv_cause_t (0 = plausible). */
static uint8_t plausibility(const zv_config_t *c, uint64_t t, zv_src_t *st, zv_real_t v) {
  uint8_t cause = ZV_CAUSE_NONE;
  bool in_range;
  if (!zv_finite(v)) return ZV_CAUSE_NONFINITE;
  in_range = c->range_lo_c <= v && v <= c->range_hi_c;
  if (!in_range) cause = ZV_CAUSE_RANGE;
  if (!cause && st->has_last && t > st->last_us && zv_finite(st->last_c)) {
    zv_real_t rate = (zv_real_t)fabs(v - st->last_c) / us_to_s(t - st->last_us);
    if (rate > c->max_rate_c_per_s) cause = ZV_CAUSE_RATE;
  }
  if (!in_range) {
    /* an out-of-range sample neither counts towards nor resets a stuck run */
  } else if (!st->has_const || !((zv_real_t)fabs(v - st->const_c) <= c->stuck_eps_c)) {
    st->const_c = v;
    st->const_since_us = t;
    st->has_const = true;
    st->const_n = 1;
  } else if (st->const_n < 0xFFFFFFFFu) {
    st->const_n++;
  }
  if (!cause && (double)(t - st->const_since_us) >= c->stuck_s * 1e6 && st->const_n >= c->stuck_min_samples)
    cause = ZV_CAUSE_STUCK;
  return cause;
}

/* Supervisor._thermal */
static void thermal(zv_supervisor_t *s, uint64_t t, uint8_t n, uint8_t i, zv_real_t v, zv_outbuf_t *out) {
  const zv_config_t *c = s->cfg;
  zv_src_t *st = &s->src[n][i];
  zv_real_t red = c->red_c[n], yellow = c->yellow_c[n], crit = c->critical_c[n];
  zv_real_t hyst = c->hysteresis_c;
  double persist = c->persist_s * 1e6;
  bool has_prev, red_trip, crit_trip;
  uint64_t prev_us;
  uint8_t cause, j;

  st->seen = true;
  has_prev = st->has_last;
  prev_us = st->last_us;
  cause = plausibility(c, t, st, v);
  /* an out-of-range sample is not the reference of the next rate check */
  if (zv_finite(v) && cause != ZV_CAUSE_RANGE) {
    st->last_c = v;
    st->last_us = t;
    st->has_last = true;
  }
  if (cause) isolate_source(s, t, n, i, cause, out);
  if (st->isolated) return;   /* an untrusted source never drives limits */

  if (v >= yellow && !st->yellow) {
    st->yellow = true;
    emit_event(out, t, ZV_EV_LIMIT_YELLOW, ZV_SEV_MEDIUM, ZV_ACT_WARN, 1, n, i, NONE, v, yellow, 0);
  } else if (v < yellow - hyst) {
    st->yellow = false;
  }

  if (v >= red) {
    if (!st->has_red_since) {
      st->red_since_us = t;
      st->has_red_since = true;
    }
  } else {
    st->has_red_since = false;
  }
  if (v >= crit) {
    if (!st->has_crit_since) {
      st->crit_since_us = t;
      st->has_crit_since = true;
    }
  } else {
    st->has_crit_since = false;
  }
  if (v < red - hyst) st->red = false;
  if (v < crit - hyst) st->critical = false;

  /* persisted(since): (t - since) + period >= persist; period = inf for the first sample */
  red_trip = st->has_red_since && (!has_prev || (double)((t - st->red_since_us) + (t - prev_us)) >= persist);
  if (red_trip && !st->red) {
    bool node_was_red = false;
    for (j = 0; j < c->n_sources; j++)
      if (valid(&s->src[n][j]) && s->src[n][j].red) node_was_red = true;
    st->red = true;
    if (!node_was_red)
      emit_event(out, t, ZV_EV_LIMIT_RED, ZV_SEV_HIGH, ZV_ACT_SHED, 2, n, i, NONE, v, red, 0);
    go_safe(s, t, ZV_EV_LIMIT_RED, n, NONE, out);
  }
  crit_trip = st->has_crit_since &&
              (!has_prev || (double)((t - st->crit_since_us) + (t - prev_us)) >= persist);
  if (crit_trip && !st->critical) {
    bool node_was_crit = false;
    for (j = 0; j < c->n_sources; j++)
      if (valid(&s->src[n][j]) && s->src[n][j].critical) node_was_crit = true;
    st->critical = true;
    if (!node_was_crit)
      emit_event(out, t, ZV_EV_CRITICAL, ZV_SEV_CRITICAL, ZV_ACT_SURVIVAL, 2, n, i, NONE, v, crit, 0);
    go_survival(s, t, n, out);
  }
}

/* Supervisor._power_check */
static void power_check(zv_supervisor_t *s, uint64_t t, uint8_t g, zv_real_t w, zv_outbuf_t *out) {
  const zv_config_t *c = s->cfg;
  zv_pwr_t *p = &s->pwr[g];
  zv_real_t limit = s->commanded[g] + c->power_margin_w;
  bool prot;
  p->over = w > limit;
  if (!p->over) {
    p->has_over_since = false;
    return;
  }
  if (!p->has_over_since) {
    p->over_since_us = t;
    p->has_over_since = true;
  }
  if (p->tripped || (double)(t - p->over_since_us) < c->power_persist_s * 1e6) return;
  p->tripped = true;
  prot = ((c->protected_mask >> g) & 1u) != 0;
  emit_event(out, t, ZV_EV_OVERCURRENT, ZV_SEV_HIGH, prot ? ZV_ACT_SAFE : ZV_ACT_SHED, 2, NONE, NONE, g, w,
             limit, 0);
  if (!prot) {
    s->faulted_mask |= (uint8_t)(1u << g);
    shed(s, t, g, 0.0, out);
  }
  go_safe(s, t, ZV_EV_OVERCURRENT, NONE, g, out);
}

/* Supervisor.load_interlock: zv_block_t */
static uint8_t load_interlock(const zv_supervisor_t *s, uint8_t g, zv_real_t w, bool authorised) {
  const zv_config_t *c = s->cfg;
  if (w <= s->commanded[g]) return ZV_BLOCK_NONE;   /* a reduction is always allowed */
  if ((s->faulted_mask >> g) & 1u) return ZV_BLOCK_FAULTED;
  if (c->group_heats[g] & hot_mask(s)) return ZV_BLOCK_HOT;
  if (c->group_heats[g] & s->blind_mask) return ZV_BLOCK_BLIND;
  if (!authorised) {
    if (w > c->cmd_max_load_w) return ZV_BLOCK_MAX_LOAD;
    if ((c->heater_mask >> g) & 1u) return ZV_BLOCK_HEATER;
    if (w > c->nominal_w[g] * c->cmd_hazard_factor) return ZV_BLOCK_HAZARD;
  }
  return ZV_BLOCK_NONE;
}

/* Supervisor._blocked */
static void blocked(zv_outbuf_t *out, uint64_t t, uint8_t g, zv_real_t value, zv_real_t limit,
                    zv_action_t act, uint8_t why) {
  emit_event(out, t, ZV_EV_CMD_BLOCKED, ZV_SEV_LOW, act, 2, NONE, NONE, g, value, limit, why);
}

/* Supervisor.command_load */
static bool command_load(zv_supervisor_t *s, uint8_t g, zv_real_t w, bool authorised, uint64_t t,
                         zv_outbuf_t *out) {
  zv_real_t cap = 0.0;
  bool limited;
  uint8_t why;
  if (g >= s->cfg->n_groups || !zv_finite(w) || w < 0) {
    blocked(out, t, g < s->cfg->n_groups ? g : (uint8_t)NONE, w, 0.0, ZV_ACT_REJECTED, ZV_BLOCK_NONE);
    return false;
  }
  if (((s->cfg->fixed_mask >> g) & 1u) && w != s->commanded[g]) {
    blocked(out, t, g, w, s->commanded[g], ZV_ACT_REJECTED, ZV_BLOCK_NONE);
    return false;
  }
  why = load_interlock(s, g, w, authorised);
  if (why) {
    blocked(out, t, g, w, s->commanded[g], ZV_ACT_BLOCKED, why);
    return false;
  }
  if ((s->faulted_mask >> g) & 1u) {
    limited = true;
    cap = 0.0;
  } else {
    limited = cap_of(s, s->mode, g, &cap);
  }
  if (!limited || w <= cap) {
    s->commanded[g] = w;
    emit_load(out, t, g, w);
    return true;
  }
  if (cap <= 0.0) {
    blocked(out, t, g, w, cap, ZV_ACT_BLOCKED, ZV_BLOCK_NONE);
    return false;
  }
  s->commanded[g] = cap;
  blocked(out, t, g, w, cap, ZV_ACT_CLAMPED, ZV_BLOCK_NONE);
  emit_load(out, t, g, cap);
  return false;
}

/* ------------------------------------------------------------------ public API */
uint32_t zv_sizeof(void) { return (uint32_t)sizeof(zv_supervisor_t); }

zv_supervisor_t *zv_static_instance(void) { return &g_instance; }

uint32_t zv_sizeof_outbuf(void) { return (uint32_t)sizeof(zv_outbuf_t); }

void zv_outbuf_clear(zv_outbuf_t *out) {
  if (out) {
    out->n = 0;
    out->dropped = 0;
  }
}

int zv_init_cfg(zv_supervisor_t *s, const zv_config_t *cfg, uint64_t t_us, bool self_test_ok,
                zv_outbuf_t *out) {
  uint8_t g;
  if (s == NULL || cfg == NULL) return -1;
  if (cfg->n_nodes > ZV_MAX_NODES || cfg->n_groups > ZV_MAX_GROUPS || cfg->n_sources > ZV_MAX_SOURCES)
    return -1;
  memset(s, 0, sizeof *s);
  s->cfg = cfg;
  s->mode = ZV_BOOT;
  s->self_test_ok = self_test_ok;
  /* power-up state = BOOT caps (heaters off): min(nominal_w, cap_w(BOOT, g)) */
  for (g = 0; g < cfg->n_groups; g++) {
    zv_real_t cap;
    s->commanded[g] = cfg->nominal_w[g];
    if (cap_of(s, ZV_BOOT, g, &cap) && cap < s->commanded[g]) s->commanded[g] = cap;
  }
  tick(s, t_us, out);   /* the first input: watchdog start + BOOT self-test */
  return 0;
}

int zv_init(zv_supervisor_t *s, uint64_t t_us, bool self_test_ok, zv_outbuf_t *out) {
  return zv_init_cfg(s, &zv_config_default, t_us, self_test_ok, out);
}

void zv_tick(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out) { tick(s, t_us, out); }

void zv_on_thermal(zv_supervisor_t *s, uint8_t node, uint8_t source, float temp_c, uint64_t t_us,
                   zv_outbuf_t *out) {
  tick(s, t_us, out);
  if (node >= s->cfg->n_nodes || source >= s->cfg->n_sources) return;
  thermal(s, s->t_us, node, source, (zv_real_t)temp_c, out);
}

void zv_on_power(zv_supervisor_t *s, uint8_t group, float power_w, uint64_t t_us, zv_outbuf_t *out) {
  tick(s, t_us, out);
  if (group >= s->cfg->n_groups || !zv_finite((zv_real_t)power_w)) return;
  power_check(s, s->t_us, group, (zv_real_t)power_w, out);
}

void zv_on_heartbeat(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out) {
  tick(s, t_us, out);
  s->hb_us = s->t_us;
  s->has_hb = true;
  s->host_lost = false;
}

bool zv_request_load(zv_supervisor_t *s, uint8_t group, float power_w, bool authorised, uint64_t t_us,
                     zv_outbuf_t *out) {
  tick(s, t_us, out);
  return command_load(s, group, (zv_real_t)power_w, authorised, s->t_us, out);
}

/* Supervisor.recover */
int zv_recover(zv_supervisor_t *s, uint64_t t_us, zv_outbuf_t *out) {
  uint8_t n, i, g;
  bool breach;
  tick(s, t_us, out);
  breach = breach_active(s);
  if (s->mode == ZV_BOOT) return ZV_RECOVER_BOOT;
  if (!legal(s->mode, ZV_NOMINAL)) return ZV_RECOVER_ILLEGAL;
  if (breach) return ZV_RECOVER_BREACH;
  transition(s, ZV_NOMINAL, ZV_EV_RECOVER, NONE, NONE, s->t_us, out);
  for (n = 0; n < ZV_MAX_NODES; n++)
    for (i = 0; i < ZV_MAX_SOURCES; i++) s->src[n][i].isolated = false;
  s->blind_mask = 0;
  s->group_iso_mask = 0;
  s->faulted_mask = 0;
  for (g = 0; g < ZV_MAX_GROUPS; g++) {
    s->pwr[g].tripped = false;
    s->pwr[g].has_over_since = false;
  }
  s->hb_us = s->t_us;   /* a telecommand proves ground contact */
  s->has_hb = true;
  s->host_lost = false;
  return ZV_RECOVER_OK;
}

void zv_run_self_test(zv_supervisor_t *s, bool ok, uint64_t t_us, zv_outbuf_t *out) {
  tick(s, t_us, out);
  run_self_test(s, ok, s->t_us, out);
}

/* Supervisor._isolate (thermal channel) */
void zv_on_external_l0(zv_supervisor_t *s, uint8_t node, uint8_t source, zv_cause_t cause, uint64_t t_us,
                       zv_outbuf_t *out) {
  uint8_t base = (uint8_t)((unsigned)cause & 0x0Fu);
  tick(s, t_us, out);
  if (!((s->cfg->external_cause_mask >> base) & 1u)) return;
  if (!s->cfg->accept_external_l0) return;
  if (node >= s->cfg->n_nodes) return;
  if (source != NONE) {
    if (source >= s->cfg->n_sources) return;
    s->src[node][source].seen = true;
    isolate_source(s, s->t_us, node, source, (uint8_t)(base | ZV_CAUSE_EXTERNAL), out);
  } else {
    go_blind(s, s->t_us, node, NONE, (uint8_t)(base | ZV_CAUSE_EXTERNAL), out);
  }
}

/* Supervisor._isolate -> _isolate_channel("power.<group>") */
void zv_on_external_l0_group(zv_supervisor_t *s, uint8_t group, zv_cause_t cause, uint64_t t_us,
                             zv_outbuf_t *out) {
  uint8_t base = (uint8_t)((unsigned)cause & 0x0Fu);
  tick(s, t_us, out);
  if (!((s->cfg->external_cause_mask >> base) & 1u)) return;
  if (!s->cfg->accept_external_l0 || group >= s->cfg->n_groups) return;
  if ((s->group_iso_mask >> group) & 1u) return;
  s->group_iso_mask |= (uint8_t)(1u << group);
  emit_event(out, s->t_us, ZV_EV_ISOLATE, ZV_SEV_MEDIUM, ZV_ACT_ISOLATE, 1, NONE, NONE, group, 0.0, 0.0,
             (uint8_t)(base | ZV_CAUSE_EXTERNAL));
  degrade(s, s->t_us, NONE, group, out);
}

/* ------------------------------------------------------------------ queries */
zv_mode_t zv_mode(const zv_supervisor_t *s) { return s->mode; }

float zv_commanded_w(const zv_supervisor_t *s, uint8_t group) {
  return group < s->cfg->n_groups ? (float)s->commanded[group] : 0.0f;
}

zv_real_t zv_commanded_exact(const zv_supervisor_t *s, uint8_t group) {
  return group < s->cfg->n_groups ? s->commanded[group] : 0.0;
}

bool zv_is_blind(const zv_supervisor_t *s, uint8_t node) {
  return node < s->cfg->n_nodes && ((s->blind_mask >> node) & 1u);
}

bool zv_host_lost(const zv_supervisor_t *s) { return s->host_lost; }

bool zv_is_isolated(const zv_supervisor_t *s, uint8_t node, uint8_t source) {
  return node < s->cfg->n_nodes && source < s->cfg->n_sources && s->src[node][source].isolated;
}

bool zv_is_faulted(const zv_supervisor_t *s, uint8_t group) {
  return group < s->cfg->n_groups && ((s->faulted_mask >> group) & 1u);
}

bool zv_is_hot(const zv_supervisor_t *s, uint8_t node) { return node < s->cfg->n_nodes && node_hot(s, node); }

uint64_t zv_time_us(const zv_supervisor_t *s) { return s->t_us; }

const zv_config_t *zv_config(const zv_supervisor_t *s) { return s->cfg; }

const char *zv_mode_name(zv_mode_t m) {
  static const char *const names[] = {"BOOT", "NOMINAL", "DEGRADED", "SAFE", "SURVIVAL"};
  return ((unsigned)m < 5u) ? names[m] : NULL;
}

/* Wire event codes of the reference. ZV_EV_CRITICAL is sent as FDIR_LIMIT_RED with
 * severity CRITICAL (action "survival"), exactly as supervisor.py does; SELF_TEST and
 * RECOVER only appear as MODE_CHANGE reasons. */
const char *zv_event_name(zv_event_code_t c) {
  static const char *const names[] = {
      "FDIR_LIMIT_YELLOW", "FDIR_LIMIT_RED", "FDIR_LOAD_SHED", "FDIR_ISOLATE", "FDIR_HOST_LOST",
      "FDIR_OVERCURRENT", "FDIR_CMD_BLOCKED", "FDIR_LIMIT_RED", "FDIR_SELF_TEST", "FDIR_RECOVER"};
  return ((unsigned)c < sizeof names / sizeof names[0]) ? names[c] : NULL;
}

const char *zv_node_name(const zv_supervisor_t *s, uint8_t node) {
  return node < s->cfg->n_nodes ? s->cfg->node_names[node] : NULL;
}

const char *zv_group_name(const zv_supervisor_t *s, uint8_t group) {
  return group < s->cfg->n_groups ? s->cfg->group_names[group] : NULL;
}

const char *zv_source_name(const zv_supervisor_t *s, uint8_t source) {
  return source < s->cfg->n_sources ? s->cfg->source_names[source] : NULL;
}

uint8_t zv_node_index(const zv_supervisor_t *s, const char *name) {
  uint8_t i;
  for (i = 0; name && i < s->cfg->n_nodes; i++)
    if (strcmp(s->cfg->node_names[i], name) == 0) return i;
  return NONE;
}

uint8_t zv_group_index(const zv_supervisor_t *s, const char *name) {
  uint8_t i;
  for (i = 0; name && i < s->cfg->n_groups; i++)
    if (strcmp(s->cfg->group_names[i], name) == 0) return i;
  return NONE;
}
