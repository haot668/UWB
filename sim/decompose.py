"""Error budget of the downlink TDOA chain, in one unified time base.

The Tag builds its observable (shared/fusion_tag/fusion_tag.c):

    toa_eq = rx_local - slot * slot_eff - tx_err
    TDOA(m,r) = toa_eq(m) - toa_eq(r)

Written out in the Tag's own timebase and compared with the geometric
truth, the TDOA error splits EXACTLY into two terms:

    meas = TDOA_used - TDOA_ideal = A + B

    A = rate * (D_m - D_r) - slot_m * slot_eff_m + slot_r * slot_eff_r
    B = tx_err_r - tx_err_m

    D_x          true departure instant of the frame (global true time)
    rate         the Tag's clock rate (everything is in the Tag domain)
    slot_eff_x   the slot length the Tag actually applied to that frame
    tx_err_x     the departure deviation the anchor published in that frame

A is the grid/slot alignment error, B the published truncation difference
(truncation is +-255 DTU and changes every frame, so B is a saw-tooth).
A itself splits into

    A_phase = rate*(prog_true_m - prog_true_r) - slot_m*slot_eff_m
              + slot_r*slot_eff_r          (grid phase / slot alignment)
    A_tx    = rate*(delta_true_m/rate_m - delta_true_r/rate_r)
                                           (real TX pipeline delay)

so that a non-zero A_phase means the slot spacing the Tag assumes is not
the spacing the anchors really use, and a non-zero A_tx means the TX
delay calibration (tx_delay_note) is off.

The identity is exact: the closure residual (meas - (A+B)) is 0 up to the
integer rounding of rx_local (+-0.5 DTU).

This module is a pure diagnostic: it changes nothing in the simulation.
"""

import math

import engine
from proto import CM_PER_DTU_F


def _stats(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return None
    n = len(vals)
    mean = sum(vals) / float(n)
    if n > 1:
        var = sum((v - mean) ** 2 for v in vals) / float(n - 1)
    else:
        var = 0.0
    return {"n": n, "mean": mean, "sigma": math.sqrt(var),
            "min": min(vals), "max": max(vals),
            "absmax": max(abs(v) for v in vals)}


def _lin(xs, ys):
    """slope / pearson of ys against xs."""
    if len(xs) < 3:
        return None
    mx = sum(xs) / len(xs)
    my = sum(ys) / len(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    syy = sum((y - my) ** 2 for y in ys)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    if sxx <= 0.0 or syy <= 0.0:
        return None
    return {"n": len(xs), "slope": sxy / sxx, "pearson": sxy / math.sqrt(sxx * syy),
            "offset": my - (sxy / sxx) * mx}


def _fmt(st, scale=1.0, unit=""):
    if not st:
        return "-"
    return "%+9.1f+-%-7.1f %s" % (st["mean"] * scale, st["sigma"] * scale, unit)


def analyze(sim):
    """Return the error budget of every Tag in the simulation."""
    out = {"scenario": sim.name, "cm_per_dtu": CM_PER_DTU_F}

    # ---- 1. TX pipeline calibration residual, per anchor -------------- #
    dres = {}
    for rank, hist in sim.dep_hist.items():
        dres[rank] = _stats([h["delta_true"] - h["delta_est"] for h in hist])

    # ---- 2. per frame TDOA decomposition ------------------------------- #
    frames = []
    for rec in sim.decomp:
        tdoa = rec.get("tdoa")
        ref = rec.get("ref")
        if tdoa is None or not ref:
            continue
        tag = sim.tags.get(rec["tag"])
        if tag is None:
            continue
        m_anchor = sim.anchors.get(rec["rank"])
        r_anchor = sim.anchors.get(ref["rank"])
        if m_anchor is None or r_anchor is None:
            continue
        rate = rec["rate"]
        dm = engine.dist_cm(tag.phys_cm, m_anchor.phys_cm)
        dr = engine.dist_cm(tag.phys_cm, r_anchor.phys_cm)
        # geometric TDOA: straight-line distances with the real coordinates
        ideal_geom = (dm - dr) * engine.DTU_PER_CM * rate
        # TDOA that the two REAL propagation paths produced, expressed in the
        # tag timebase.  Using this as the reference keeps the closure
        # identity exact even when the propagation is noisy.
        ideal_prop = (rec["prop_true"] - ref["prop_true"]) * rate
        # how far the actual propagation deviates from the geometry
        prop_err = ideal_prop - ideal_geom

        A = (rate * (rec["departure_true"] - ref["departure_true"])
             - rec["slot"] * rec["slot_eff"] + ref["slot"] * ref["slot_eff"])
        B = (ref["tx_err"] or 0) - (rec["tx_err"] or 0)
        meas = tdoa - ideal_prop

        a_phase = None
        if rec.get("prog_true") is not None and ref.get("prog_true") is not None:
            a_phase = (rate * (rec["prog_true"] - ref["prog_true"])
                       - rec["slot"] * rec["slot_eff"]
                       + ref["slot"] * ref["slot_eff"])
        a_tx = None
        if rec.get("delta_true") is not None and ref.get("delta_true") is not None:
            a_tx = rate * (rec["delta_true"] / rec["sender_rate"]
                           - ref["delta_true"] / ref["sender_rate"])

        slot_err = None
        dslot = rec["slot"] - ref["slot"]
        if dslot:
            slot_err = (rate * (rec["departure_true"] - ref["departure_true"])
                        / float(dslot)) - rec["slot_eff"]

        frames.append({
            "tag": rec["tag"], "rank": rec["rank"], "ref": ref["rank"],
            "cycle": rec["cycle"], "tdoa": tdoa,
            "ideal_geom": ideal_geom, "ideal_prop": ideal_prop,
            "prop_err": prop_err,
            "meas": meas, "A": A, "B": B, "A_phase": a_phase, "A_tx": a_tx,
            "slot_err": slot_err, "slot": rec["slot"], "ref_slot": ref["slot"],
        })

    per_rank = {}
    for f in frames:
        per_rank.setdefault((f["tag"], f["rank"]), []).append(f)

    members = {}
    for (tagname, rank), fl in sorted(per_rank.items()):
        members["%s/%d" % (tagname, rank)] = {
            "tag": tagname, "rank": rank, "ref": fl[0]["ref"],
            "slot": fl[0]["slot"],
            "meas": _stats([f["meas"] for f in fl]),
            "prop_err": _stats([f["prop_err"] for f in fl]),
            "geom_err": _stats([f["meas"] + f["prop_err"] for f in fl]),
            "A": _stats([f["A"] for f in fl]),
            "B": _stats([f["B"] for f in fl]),
            "A_phase": _stats([f["A_phase"] for f in fl]),
            "A_tx": _stats([f["A_tx"] for f in fl]),
            "slot_err": _stats([f["slot_err"] for f in fl]),
            "closure": _stats([f["meas"] - (f["A"] + f["B"]) for f in fl]),
        }

    # ---- 3. global closure -------------------------------------------- #
    pred = [f["A"] + f["B"] for f in frames]
    meas = [f["meas"] for f in frames]
    closure = {
        "resid": _stats([m - p for m, p in zip(meas, pred)]),
        "fit": _lin(pred, meas),
    }

    # ---- 4. common mode (per cycle, over the members) ------------------ #
    by_cycle = {}
    for f in frames:
        by_cycle.setdefault((f["tag"], f["cycle"]), []).append(f)
    cm_rows = []
    for key in sorted(by_cycle):
        fl = by_cycle[key]
        if len(fl) < 2:
            continue
        cm_rows.append({
            "tag": key[0], "cycle": key[1], "n": len(fl),
            "meas_mean": sum(f["meas"] for f in fl) / len(fl),
            "A_mean": sum(f["A"] for f in fl) / len(fl),
            "B_mean": sum(f["B"] for f in fl) / len(fl),
        })
    common = {
        "rows": cm_rows,
        "meas_mean": _stats([r["meas_mean"] for r in cm_rows]),
        "A_mean": _stats([r["A_mean"] for r in cm_rows]),
        "B_mean": _stats([r["B_mean"] for r in cm_rows]),
    }

    # ---- 5. what the solver actually used ------------------------------ #
    solver_view = []
    for name, tag in sim.tags.items():
        z = None
        for zid in sorted(tag.zones.keys()):
            if tag.zones[zid].seen:
                z = tag.zones[zid]
                break
        if z is None or z.ref_rank is None:
            continue
        ref = tag.trackers.get(z.ref_rank)
        if ref is None:
            continue
        ref_anchor = sim.anchors.get(z.ref_rank)
        d_ref = engine.dist_cm(tag.phys_cm,
                               ref_anchor.phys_cm if ref_anchor else ref.coord)
        for rank, tr in sorted(tag.trackers.items()):
            if rank == z.ref_rank or not tr.tdoa_win.n:
                continue
            ma = sim.anchors.get(rank)
            ideal = None
            if ma is not None:
                ideal = (engine.dist_cm(tag.phys_cm, ma.phys_cm) - d_ref) \
                    * engine.DTU_PER_CM
            solver_view.append({
                "tag": name, "rank": rank, "n": tr.tdoa_win.n,
                "mean_dtu": tr.tdoa_win.mean,
                "sigma_cm": tr.tdoa_win.sigma_cm,
                "rej": tr.tdoa_win.rej,
                "weight": tr.tdoa_win.weight(),
                "ideal_dtu": ideal,
                "err_cm": (None if ideal is None else
                           (tr.tdoa_win.mean - ideal) * CM_PER_DTU_F),
                "window": list(tr.tdoa_win.hist),
            })

    # ---- 6. the solves ------------------------------------------------- #
    # The solver sees the CONFIGURED anchor coordinates.  A solution that
    # lands far outside their bounding box is the "far branch" of the TDOA
    # hyperboloids: geometrically valid, physically nonsense, and the GN
    # iteration accepts it because the residual there is small.
    box = None
    if sim.anchors:
        bx = [a.cfg_cm[0] for a in sim.anchors.values()]
        by = [a.cfg_cm[1] for a in sim.anchors.values()]
        bz = [a.cfg_cm[2] for a in sim.anchors.values()]
        box = (min(bx), max(bx), min(by), max(by), min(bz), max(bz))
    MARGIN_CM = 100.0

    def _far(pos):
        """True when the solution is geometrically out of the deployment.

        The tag lives on the floor, i.e. BELOW the anchor plane, so a low z
        is normal.  What is never normal is a solution outside the anchor
        footprint in x/y, or one that floats far ABOVE the anchor plane:
        both are the far branch of the TDOA hyperboloids.
        """
        if box is None:
            return False
        return (pos["x_cm"] < box[0] - MARGIN_CM or
                pos["x_cm"] > box[1] + MARGIN_CM or
                pos["y_cm"] < box[2] - MARGIN_CM or
                pos["y_cm"] > box[3] + MARGIN_CM or
                pos["z_cm"] > box[5] + MARGIN_CM)

    solves = []
    for name, recs in sim.solutions.items():
        for r in recs:
            if r.get("pos") is None:
                continue
            solves.append({
                "tag": name, "t_ms": r["t_ms"], "err_cm": r["err_cm"],
                "rms_cm": r.get("rms_cm"),
                "n_valid": r["info"].get("n_valid"),
                "n_inlier": r["info"].get("n_inlier"),
                "used_2d": r["info"].get("used_2d"),
                "n_distinct": r["info"].get("n_distinct"),
                "reason": r["info"].get("reason"),
                "x_cm": r["pos"]["x_cm"], "y_cm": r["pos"]["y_cm"],
                "z_cm": r["pos"]["z_cm"],
                "far_branch": _far(r["pos"]),
            })
    worst = sorted(solves, key=lambda s: -s["err_cm"])[:8]
    n_degraded = len([s for s in solves if s.get("used_2d")])
    n_far = len([s for s in solves if s.get("far_branch")])
    degr = {
        "n": len(solves),
        "degraded_2d": n_degraded,
        "far_branch": n_far,
        "err_mean_far": _stats([s["err_cm"] for s in solves
                                if s.get("far_branch")]),
        "frac_2d": (float(n_degraded) / len(solves)) if solves else None,
        "err_mean_2d": _stats([s["err_cm"] for s in solves
                               if s.get("used_2d")]),
        "err_mean_3d": _stats([s["err_cm"] for s in solves
                               if not s.get("used_2d")]),
    }

    out["tx_delay_residual"] = dres
    out["members"] = members
    out["closure"] = closure
    out["common_mode"] = common
    out["solver_view"] = solver_view
    out["degradation"] = degr
    out["solves"] = {
        "n": len(solves),
        "err_mean_cm": (sum(s["err_cm"] for s in solves) / len(solves))
                       if solves else None,
        "err_max_cm": max((s["err_cm"] for s in solves)) if solves else None,
        "worst": worst,
    }
    return out


def format_report(res):
    cm = res["cm_per_dtu"]
    L = []
    L.append("=== TDOA error budget: %s ===" % res["scenario"])

    L.append("")
    L.append("-- TX pipeline calibration residual (delta_true - delta_est) --")
    for rank in sorted(res["tx_delay_residual"]):
        st = res["tx_delay_residual"][rank]
        L.append("  anchor %-5d %s dtu   (%.2f cm)" %
                 (rank, _fmt(st, 1.0, "dtu"), st["mean"] * cm if st else 0))

    L.append("")
    L.append("-- per member: meas / A / B (dtu) --")
    L.append("  (meas = TDOA_used - TDOA_actual_propagation)")
    L.append("  %-12s %-4s %-22s %-22s %-22s %-22s %-14s" %
             ("tag/rank", "slot", "meas (dtu)", "A (dtu)", "B (dtu)",
              "prop_err (dtu)", "closure"))
    for key in sorted(res["members"]):
        m = res["members"][key]
        L.append("  %-12s %-4d %-22s %-22s %-22s %-22s %-14s" %
                 (key, m["slot"], _fmt(m["meas"]), _fmt(m["A"]), _fmt(m["B"]),
                  _fmt(m["prop_err"]), _fmt(m["closure"])))

    L.append("")
    L.append("-- A split: phase vs TX delay --")
    L.append("  %-12s %-22s %-22s %-22s" %
             ("tag/rank", "A_phase (dtu)", "A_tx (dtu)", "slot err/slot"))
    for key in sorted(res["members"]):
        m = res["members"][key]
        L.append("  %-12s %-22s %-22s %-22s" %
                 (key, _fmt(m["A_phase"]), _fmt(m["A_tx"]),
                  _fmt(m["slot_err"], 1.0, "dtu/slot")))

    c = res["closure"]
    L.append("")
    L.append("-- closure: meas vs (A+B) --")
    L.append("  resid %s dtu   fit %s" % (_fmt(c["resid"]),
          ("slope=%.4f pearson=%.4f n=%d" %
           (c["fit"]["slope"], c["fit"]["pearson"], c["fit"]["n"]))
          if c["fit"] else "-"))

    cmn = res["common_mode"]
    L.append("")
    L.append("-- common mode per cycle --")
    L.append("  meas %s dtu   A %s dtu   B %s dtu" %
             (_fmt(cmn["meas_mean"]), _fmt(cmn["A_mean"]), _fmt(cmn["B_mean"])))

    L.append("")
    L.append("-- solver input (TDOA window actually used) --")
    L.append("  %-10s %-5s %-4s %-12s %-10s %-10s" %
             ("tag", "rank", "n", "mean(dtu)", "sigma(cm)", "err(cm)"))
    for v in res["solver_view"]:
        L.append("  %-10s %-5d %-4d %-12.1f %-10.2f %-10s" %
                 (v["tag"], v["rank"], v["n"], v["mean_dtu"], v["sigma_cm"],
                  ("%.2f" % v["err_cm"]) if v["err_cm"] is not None else "-"))

    dg = res.get("degradation")
    if dg:
        L.append("")
        L.append("-- 2D degradation (z pinned to the anchor centroid) --")
        L.append("  solves=%s  degraded=%s (%.0f%%)" %
                 (dg["n"], dg["degraded_2d"],
                  100.0 * (dg["frac_2d"] or 0.0)))
        L.append("  err_mean 2D=%s cm   err_mean 3D=%s cm" %
                 (_fmt(dg["err_mean_2d"], 1.0, "cm"),
                  _fmt(dg["err_mean_3d"], 1.0, "cm")))
        L.append("  far-branch solutions (outside the anchor bounding box): "
                 "%s / %s   err_mean=%s cm" %
                 (dg.get("far_branch", 0), dg["n"],
                  _fmt(dg.get("err_mean_far"), 1.0, "cm")))

    sv = res["solves"]
    L.append("")
    L.append("-- solves: n=%s err_mean=%s cm err_max=%s cm --" %
             (sv["n"],
              ("%.1f" % sv["err_mean_cm"]) if sv["err_mean_cm"] is not None else "-",
              ("%.1f" % sv["err_max_cm"]) if sv["err_max_cm"] is not None else "-"))
    for w in sv["worst"]:
        L.append("   t=%8.0fms err=%7.1fcm  pos=(%.0f,%.0f,%.0f) n_valid=%s "
                 "n_inlier=%s 2D=%s FAR=%s %s" %
                 (w["t_ms"], w["err_cm"], w["x_cm"], w["y_cm"], w["z_cm"],
                  w["n_valid"], w["n_inlier"], w.get("used_2d"),
                  "Y" if w.get("far_branch") else "n", w["reason"]))
    return "\n".join(L)
