"""Autopsy engine: incident events + context -> IncidentReport."""
from __future__ import annotations

import dataclasses
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

import numpy as np

from zvezda.messages import Envelope, Mode
from zvezda.twin.channels import base_channel

from .features import FeatureResult, IncidentData, cross_checks, extract_features, split_components
from .ranking import Hypothesis, NaiveBayesRanker, combine
from .report import CONFIRM_THRESHOLD, STATUS_OPEN, IncidentReport, fmt_rel
from .signatures import UNKNOWN, SignatureLibrary, Topology

_BAND_Z = 1.645   # 90 % two-sided band from a 1-sigma value


class Autopsy:
    """Builds incident reports from a fault signature library.

    Args:
        library: a :class:`SignatureLibrary`, a path to a signature YAML, or ``None``
            for ``config/autopsy/signatures.yaml``.
    """

    def __init__(self, library: SignatureLibrary | str | Path | None = None) -> None:
        self.lib = library if isinstance(library, SignatureLibrary) else SignatureLibrary.load(library)

    # ------------------------------------------------------------ public
    def build(self, incident_events: Iterable[Envelope], context: Iterable[Envelope],
              meta: Mapping[str, Any] | None = None) -> IncidentReport:
        """Build the report for one incident.

        Args:
            incident_events: the incident's Event envelopes (ANOM_*, PLAUS_*, may include
                INCIDENT_* and FDIR_* events).
            context: surrounding telemetry: Residual, ThermalReading, PowerReading,
                LoadCommand, TwinPrediction (now-cast), Event (FDIR etc.), ModeChange.
            meta: ``incident_id``, ``config_hash``, ``git_sha``, ``recording``; optional
                ``ground_truth`` (str | dict | list), ``reveal`` (bool), ``confirmed``
                (bool or fault label), ``t_limit_cross_us`` (int | None), ``limit_c``,
                ``limit_channel``, ``topology`` (Topology or mapping), ``t_from_us``/``t_to_us``,
                ``mode`` (mode at t0 when no ModeChange is in context).
        """
        meta = dict(meta or {})
        lib = self._library_for(meta)
        data = IncidentData.parse(incident_events, context, lib, meta)
        comps = split_components(data) or [[]]
        frs = [extract_features(data, c) for c in comps]
        ranker = NaiveBayesRanker(lib)
        rankings = [ranker.rank(fr.values) for fr in frs]
        post = combine(rankings)
        if not data.alarms:
            # nothing to explain: all mass on UNKNOWN rather than on whichever fault likes "quiet"
            post = {k: (1.0 if k == UNKNOWN else 0.0) for k in post}
            rankings[0].evidence[UNKNOWN] = (("no anomaly or plausibility alarm in the incident",), ())
        hyps: list[Hypothesis] = []
        for k, p in post.items():
            best = max(range(len(rankings)), key=lambda i: (rankings[i].posterior[k], -i))
            pro, con = rankings[best].evidence[k]
            if k == UNKNOWN:
                name, kind = "UNKNOWN", "unknown"
            else:
                sig = lib.faults[k]
                name, kind = sig.name, sig.kind
            hyps.append(Hypothesis(fault=k, name=name, kind=kind, prob=float(p), evidence_for=pro,
                                   evidence_against=con, component=best, log_lr=rankings[best].log_lr[k]))
        hyps.sort(key=lambda h: (-round(h.prob, 12), h.fault == UNKNOWN, h.fault))

        t0 = data.t_first_us
        mode_from, mode_to = self._modes(data, meta, t0)
        measured = self._measured(data, frs)
        timeline = self._timeline(data, meta, t0)
        correlation = self._correlation(data, frs, t0)
        reveal = bool(meta.get("reveal", False))
        gt_text, gt_labels = (None, None)
        if reveal and meta.get("ground_truth") is not None:
            gt_text, gt_labels = format_ground_truth(meta["ground_truth"])
        top = hyps[0]
        conf = meta.get("confirmed", False)
        confirmed = (top.fault != UNKNOWN and top.prob > CONFIRM_THRESHOLD
                     and (conf is True or (isinstance(conf, str) and lib.canonical(conf) == top.fault)))
        status = (f"ROOT CAUSE CONFIRMED — {top.name} (p = {top.prob:.2f}, confirmed by operator)"
                  if confirmed else STATUS_OPEN)
        incident_id = str(meta.get("incident_id") or data.incident_meta.get("incident_id") or "INC-????")
        return IncidentReport(
            incident_id=incident_id, title=self._title(data, frs), severity=data.max_severity().value,
            t0_us=t0, mode_from=mode_from, mode_to=mode_to,
            config_hash=str(meta.get("config_hash", "")), git_sha=str(meta.get("git_sha", "")),
            recording=str(meta.get("recording", "")), library_hash=lib.sha256,
            measured=measured, timeline=timeline, correlation=correlation, hypotheses=hyps,
            components=[{"channels": list(fr.channels), "features": dict(fr.values), "notes": dict(fr.notes),
                         "primary_channel": fr.primary_channel} for fr in frs],
            status=status, confirmed=confirmed, ground_truth=gt_text, ground_truth_labels=gt_labels,
            extra={"window_us": [data.t_from_us, data.t_to_us]},
        )

    # ------------------------------------------------------------ helpers
    def _library_for(self, meta: Mapping[str, Any]) -> SignatureLibrary:
        topo = meta.get("topology")
        if topo is None:
            return self.lib
        if not isinstance(topo, Topology):
            topo = Topology.from_dict(topo)
        return dataclasses.replace(self.lib, topology=topo)

    @staticmethod
    def _modes(data: IncidentData, meta: Mapping[str, Any], t0: int) -> tuple[str, str]:
        default = str(meta.get("mode", Mode.NOMINAL.value))
        before = [m for t, m in data.modes if t <= t0]
        after = [m for t, m in data.modes if t > t0 and t <= data.t_to_us]
        start = before[-1].to_mode.value if before else (after[0].from_mode.value if after else default)
        end = after[-1].to_mode.value if after else start
        return start, end

    def _title(self, data: IncidentData, frs: list[FeatureResult]) -> str:
        classes = {a.cls for a in data.alarms}
        codes = {a.code for a in data.alarms}
        if "thermal" in classes:
            kind = "THERMAL ANOMALY"
        elif "power" in classes:
            kind = "POWER ANOMALY"
        elif codes == {"PLAUS_SEQ_GAP"}:
            kind = "TELEMETRY GAP"
        elif "plaus" in classes:
            kind = "SENSOR ANOMALY"
        else:
            kind = "ANOMALY"
        topo = data.lib.topology
        main = frs[0] if frs else None
        if main is None or not data.alarms:
            sub = "Unattributed"
        elif "power" in classes:
            sub = "Power distribution"
        elif main.values["primary_role"] == "exterior" and main.values["thermal_spread"] in ("few", "many"):
            sub = "Panels / environment"
        elif main.primary_channel:
            sub = topo.subsystem(base_channel(main.primary_channel).split(".", 1)[1])
        else:
            sub = data.alarms[0].channel
        return f"{kind} — {sub}"

    def _link(self, data: IncidentData, channel: str) -> dict[str, Any]:
        return {"channel": channel, "t_from_us": int(data.t_from_us), "t_to_us": int(data.t_to_us)}

    def _measured(self, data: IncidentData, frs: list[FeatureResult]) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        first_anom = next((a for a in data.alarms if a.code.startswith("ANOM_")), None)
        done: set[str] = set()
        for a in data.alarms:
            if a.channel in done:
                continue
            done.add(a.channel)
            is_first = first_anom is not None and a.channel == first_anom.channel
            if a.cls == "thermal":
                out.append(self._thermal_fact(data, a, is_first))
            elif a.cls == "power":
                out.append(self._power_fact(data, a, is_first))
            else:
                out.append(self._plaus_fact(data, a))
        all_ch = [c for fr in frs for c in fr.channels]
        for xc in cross_checks(data, all_ch):
            word = "agree within" if xc["agree"] else "apart, beyond"
            out.append({
                "kind": "cross_check", "channel": f"thermal.{xc['node']}",
                "text": (f"{xc['node']}: {xc['source_a']} {xc['value_a']:.1f} °C vs {xc['source_b']} "
                         f"{xc['value_b']:.1f} °C — {xc['diff']:.1f} °C {word} tolerance ±{xc['tol']:.1f} °C"),
                "value": round(xc["value_a"], 4), "twin_value": None, "other_value": round(xc["value_b"], 4),
                "band": None, "unit": "°C", "t_us": int(xc["t_to_us"]), "first_to_fire": False,
                "link": {"channel": f"thermal.{xc['node']}", "t_from_us": int(xc["t_from_us"]),
                         "t_to_us": int(xc["t_to_us"])},
            })
        return out

    def _peak_time(self, data: IncidentData, channel: str, onset: int, direction: str) -> tuple[int, float, float]:
        rows = [r for r in data.residuals.get(channel, []) if r[0] >= onset]
        if not rows:
            return -1, float("nan"), float("nan")
        sign = -1.0 if direction == "-" else 1.0
        best = max(rows, key=lambda r: (sign * r[1], -r[0]))
        return best[0], best[1], best[2]

    def _thermal_fact(self, data: IncidentData, a: Any, first: bool) -> dict[str, Any]:
        node = a.node
        onset = min(a.first_t_us, a.t_us)
        t, res, sigma = self._peak_time(data, a.channel, onset, a.direction)
        if t < 0:
            t = a.t_us
        srcs = data.thermal.get(node, {})
        meas = None
        if srcs:
            src = min(srcs, key=lambda s: (-len(srcs[s]), s))
            meas = _nearest(srcs[src], t)
        pred = _nearest4(data.predictions.get(node, []), t)
        twin = band = None
        if pred is not None:
            twin, band = pred[1], [pred[2], pred[3]]
        elif meas is not None and np.isfinite(res):
            twin = meas - res
            band = [twin - _BAND_Z * sigma, twin + _BAND_Z * sigma]
        if meas is None and twin is not None and np.isfinite(res):
            meas = twin + res
        label = data.lib.topology.subsystem(node)
        if meas is not None and twin is not None and band is not None:
            half = (band[1] - band[0]) / 2
            text = (f"{node} ({label}) {meas:.1f} °C vs twin {twin:.1f} °C ± {half:.1f} °C (90 % band), "
                    f"{meas - twin:+.1f} °C")
        else:
            text = f"{node} ({label}): {a.message}"
        return {"kind": "thermal", "channel": a.channel, "text": text, "value": _r(meas), "twin_value": _r(twin),
                "band": [_r(b) for b in band] if band else None, "unit": "°C", "t_us": int(t),
                "first_to_fire": first, "link": self._link(data, a.channel)}

    def _power_fact(self, data: IncidentData, a: Any, first: bool) -> dict[str, Any]:
        g = a.group or a.channel
        onset = min(a.first_t_us, a.t_us)
        t, res, sigma = self._peak_time(data, a.channel, onset, a.direction)
        if t < 0:
            t = a.t_us
        meas = _nearest(data.power.get(g, []), t)
        cmd = data.commanded(g, t)
        if cmd is None and meas is not None and np.isfinite(res):
            cmd = meas - res
        if meas is None and cmd is not None and np.isfinite(res):
            meas = cmd + res
        band = None
        if cmd is not None and np.isfinite(sigma):
            band = [cmd - _BAND_Z * sigma, cmd + _BAND_Z * sigma]
        if meas is not None and cmd is not None:
            pct = f" ({100 * (meas - cmd) / cmd:+.0f} %)" if cmd else ""
            text = f"{g} power {meas:.2f} W vs commanded {cmd:.2f} W{pct}"
        else:
            text = f"{g}: {a.message}"
        return {"kind": "power", "channel": a.channel, "text": text, "value": _r(meas), "twin_value": _r(cmd),
                "band": [_r(b) for b in band] if band else None, "unit": "W", "t_us": int(t),
                "first_to_fire": first, "link": self._link(data, a.channel)}

    def _plaus_fact(self, data: IncidentData, a: Any) -> dict[str, Any]:
        stat, thr = a.data.get("stat"), a.data.get("threshold")
        val = None
        node = a.node
        if node and data.thermal.get(node):
            srcs = data.thermal[node]
            src = min(srcs, key=lambda s: (-len(srcs[s]), s))
            val = _nearest(srcs[src], a.t_us)
        what = {"PLAUS_STUCK": "value stopped changing", "PLAUS_SEQ_GAP": "samples missing",
                "PLAUS_RANGE": "value outside physical range", "PLAUS_RATE": "implausible rate of change"}
        txt = f"{a.channel}: {what.get(a.code, a.code)} ({a.code}"
        if stat is not None and thr is not None:
            txt += f", stat {float(stat):.3g} vs threshold {float(thr):.3g}"
        txt += ")"
        if val is not None:
            txt += f"; reading {val:.2f} °C at alarm"
        return {"kind": "plausibility", "channel": a.channel, "text": txt, "value": _r(val), "twin_value": None,
                "band": None, "unit": "°C" if node else "", "t_us": int(a.t_us), "first_to_fire": False,
                "link": self._link(data, a.channel)}

    def _timeline(self, data: IncidentData, meta: Mapping[str, Any], t0: int) -> list[dict[str, Any]]:
        items: list[dict[str, Any]] = []
        seen: set[tuple[str, str, str]] = set()
        for a in data.alarms:
            key = (a.channel, a.code, a.direction)
            if key in seen:
                continue
            seen.add(key)
            if a.code.startswith("ANOM_"):
                det = a.code[5:]
                text = f"{a.cls} {det} alarm {a.direction} on {a.channel}".replace("  ", " ")
            else:
                text = f"{a.code} on {a.channel}"
            items.append({"t_us": a.t_us, "kind": "alarm", "code": a.code, "channel": a.channel,
                          "level": a.level, "text": text})
        reveal = bool(meta.get("reveal", False))
        for t, e in data.other_events:
            if not (data.t_from_us <= t <= data.t_to_us):
                continue
            if e.code.startswith("FAULT_") and not reveal:
                continue     # injection markers are ground truth; hidden until reveal
            kind = "fault" if e.code.startswith("FAULT_") else "fdir" if e.code.startswith("FDIR_") else "event"
            items.append({"t_us": t, "kind": kind, "code": e.code, "channel": e.channel, "level": e.level,
                          "text": f"{e.code}: {e.message}" if e.message else e.code})
        for t, m in data.modes:
            if data.t_from_us <= t <= data.t_to_us:
                items.append({"t_us": t, "kind": "mode", "code": "MODE", "channel": "", "level": "",
                              "text": f"mode {m.from_mode.value} → {m.to_mode.value}"
                                      + (f" ({m.reason})" if m.reason else "")})
        for t, g, old, new in data.load_changes():
            items.append({"t_us": t, "kind": "load", "code": "LOAD_CMD", "channel": f"power.{g}", "level": "",
                          "text": f"commanded load {g}: {old:.2f} W → {new:.2f} W"})
        if "t_limit_cross_us" in meta:
            tl = meta["t_limit_cross_us"]
            lim = meta.get("limit_c")
            name = f"naive {lim:g} °C limit alarm" if isinstance(lim, (int, float)) else "naive limit alarm"
            if meta.get("limit_channel"):
                name += f" on {meta['limit_channel']}"
            if tl is None:
                items.append({"t_us": data.t_to_us, "kind": "limit", "code": "LIMIT", "channel": "", "level": "",
                              "text": f"{name}: would not have fired in the window"})
            else:
                items.append({"t_us": int(tl), "kind": "limit", "code": "LIMIT", "channel": "", "level": "",
                              "text": f"{name}: would have fired at {fmt_rel(int(tl), t0)}",
                              "lead_s": round((int(tl) - t0) / 1e6, 3)})
        order = {"alarm": 0, "load": 1, "fdir": 2, "event": 3, "mode": 4, "fault": 5, "limit": 6}
        items.sort(key=lambda x: (x["t_us"], order.get(x["kind"], 9), x["channel"], x["code"]))
        for x in items:
            x["t_rel_s"] = round((x["t_us"] - t0) / 1e6, 3)
            x["t_us"] = int(x["t_us"])
        return items

    def _correlation(self, data: IncidentData, frs: list[FeatureResult], t0: int) -> list[str]:
        out: list[str] = []
        for i, fr in enumerate(frs):
            al = data.alarms_on(fr.channels)
            p = sorted({a.channel for a in al if a.cls == "power" and a.code.startswith("ANOM_")})
            th = []
            for a in al:
                if a.cls == "thermal" and a.code.startswith("ANOM_") and a.channel not in {x.channel for x in th}:
                    th.append(a)        # first alarm per thermal channel
            tch = [a.channel for a in th]
            pre = f"Group {i + 1}: " if len(frs) > 1 else ""
            if p and tch:
                pa = min((a for a in al if a.cls == "power"), key=lambda a: a.t_us)
                dt = (th[0].t_us - pa.t_us) / 1e6
                rel = "after" if dt >= 0 else "before"
                out.append(f"{pre}power alarm(s) on {', '.join(p)} and thermal alarm(s) on {', '.join(tch)} "
                           f"occurred together; first thermal alarm {abs(dt):.1f} s {rel} first power alarm")
            elif p:
                out.append(f"{pre}power alarm(s) on {', '.join(p)} with no thermal alarm in the window")
            if len(tch) >= 2:
                dirs = {a.direction for a in th}
                span = (th[-1].t_us - th[0].t_us) / 1e6
                same = f"in the same direction ({dirs.pop()})" if len(dirs) == 1 else "in mixed directions"
                out.append(f"{pre}{len(tch)} thermal nodes moved {same} within {span:.1f} s: "
                           f"{', '.join(c.split('.', 1)[1] for c in tch)}")
            pl = sorted({(a.code, a.channel) for a in al if a.cls == "plaus"})
            if pl and not p and not tch:
                out.append(f"{pre}plausibility check(s) {', '.join(f'{c} on {ch}' for c, ch in pl)} "
                           "with no residual alarm on any channel")
            elif pl:
                out.append(f"{pre}plausibility check(s) {', '.join(f'{c} on {ch}' for c, ch in pl)} "
                           "seen alongside residual alarms")
            nb = fr.notes.get("neighbour_comove")
            if nb:
                out.append(f"{pre}{nb}")
        if len(frs) > 1:
            out.append(f"Alarms form {len(frs)} groups that are not linked in the subsystem graph "
                       "(two independent processes, or one the library does not model)")
        changes = data.load_changes()
        if changes:
            for t, g, old, new in changes:
                out.append(f"Commanded load {g} changed {old:.2f} → {new:.2f} W at {fmt_rel(t, t0)}")
        else:
            out.append("No commanded load change in the window")
        for t, m in data.modes:
            if data.t_from_us <= t <= data.t_to_us:
                when = "after" if t >= t0 else "before"
                out.append(f"Mode {m.from_mode.value} → {m.to_mode.value} at {fmt_rel(t, t0)} "
                           f"({when} the first alarm)")
        return out


def format_ground_truth(gt: Any) -> tuple[str, list[str]]:
    """Text + label list for a ground truth given as str, dict or list of either."""
    items = gt if isinstance(gt, (list, tuple)) else [gt]
    texts, labels = [], []
    for g in items:
        if isinstance(g, Mapping):
            label = str(g.get("fault", g.get("label", "?")))
            args = [str(g[k]) for k in ("target",) if g.get(k) is not None]
            if g.get("magnitude") is not None:
                args.append(f"{g['magnitude']:g}{(' ' + g['unit']) if g.get('unit') else ''}"
                            if isinstance(g["magnitude"], (int, float)) else str(g["magnitude"]))
            texts.append(f"{label}({', '.join(args)})" if args else label)
        else:
            label = str(g)
            texts.append(label)
        labels.append(label)
    return " + ".join(texts), labels


def ground_truth_labels(gt: Any) -> list[str]:
    """Label list of a ground truth (see :func:`format_ground_truth`)."""
    return format_ground_truth(gt)[1]


def _nearest(rows: list[tuple[int, float]], t: int) -> float | None:
    if not rows:
        return None
    return min(rows, key=lambda r: (abs(r[0] - t), r[0]))[1]


def _nearest4(rows: list[tuple[int, float, float, float]], t: int) -> tuple[int, float, float, float] | None:
    if not rows:
        return None
    return min(rows, key=lambda r: (abs(r[0] - t), r[0]))


def _r(v: float | None) -> float | None:
    return None if v is None or not np.isfinite(v) else round(float(v), 4)
