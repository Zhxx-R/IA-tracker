"""Common independent geometry audit and per-run scores, no controller imports."""
from pathlib import Path
import sys
import zipfile
import io
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
NAMES = ["initial", "paper", "paperstop", "e7"]


def intervals(mask):
    starts = np.flatnonzero(np.diff(np.r_[0, mask, 0].astype(int)) == 1)
    ends = np.flatnonzero(np.diff(np.r_[0, mask, 0].astype(int)) == -1)
    return list(zip(starts, ends))


def first(mask):
    return np.argmax(mask) * 0.05 if mask.any() else np.nan


def geometry(t, walls):
    # SAT along world x,y and both vehicle axes. Negative iff intersecting.
    # This is a separating margin, not the Euclidean distance at a corner.
    x, y, a, qx, qy = [t[k].to_numpy() for k in ["x", "y", "yaw", "qx", "qy"]]
    c, s = np.cos(a), np.sin(a)
    forward = (qx - x) * c + (qy - y) * s
    side = (qy - y) * c - (qx - x) * s
    gap = np.hypot(np.maximum(0, abs(forward) - 0.5), np.maximum(0, abs(side) - 0.4)) - 0.25
    wall = np.full(len(t), 1e6)
    occ = np.zeros(len(t), bool)
    target_wall = np.full(len(t), 1e6)
    for l, b, r, h in walls:
        X = (l + r) / 2
        Y = (b + h) / 2
        u = (r - l) / 2
        v = (h - b) / 2
        dx = x - X
        dy = y - Y
        m = np.maximum.reduce(
            [
                abs(dx) - u - 0.5 * abs(c) - 0.4 * abs(s),
                abs(dy) - v - 0.4 * abs(c) - 0.5 * abs(s),
                abs(dx * c + dy * s) - 0.5 - u * abs(c) - v * abs(s),
                abs(-dx * s + dy * c) - 0.4 - u * abs(s) - v * abs(c),
            ]
        )
        wall = np.minimum(wall, m)
        target_wall = np.minimum(
            target_wall,
            np.hypot(np.maximum(0, abs(qx - X) - u), np.maximum(0, abs(qy - Y) - v)) - 0.25,
        )
        low = np.zeros(len(t))
        high = np.ones(len(t))
        for i, j, z, w in [(l, r, x, qx), (b, h, y, qy)]:
            delta = w - z
            flat = abs(delta) < 1e-13
            denom = np.where(flat, 1, delta)
            A = (i - z) / denom
            B = (j - z) / denom
            low = np.maximum(low, np.where(flat, 0, np.minimum(A, B)))
            high = np.minimum(
                high, np.where(flat, np.where((i <= z) & (z <= j), 1, -1), np.maximum(A, B))
            )
        occ |= low <= high
    return gap, wall, occ, target_wall


def metrics(t, ms, walls, engine):
    assert np.isfinite(t.to_numpy()).all()
    gap, wall, occ, tw = geometry(t, walls)
    a = np.abs(np.rad2deg(np.angle(np.exp(1j * (np.arctan2(t.qy - t.y, t.qx - t.x) - t.yaw)))))
    d = np.hypot(t.qx - t.x, t.qy - t.y).to_numpy()
    assert np.max(abs(a - t.angle_deg)) < 1e-6 and np.max(abs(d - t.dist_m)) < 1e-6
    lost = t.lost.to_numpy(bool)
    fov = a >= 58.75
    far = d > 5.0
    assert np.array_equal(
        lost, t.occ.to_numpy(bool) | t.fov.to_numpy(bool) | t.range.to_numpy(bool)
    )
    assert np.array_equal(fov, t.fov.to_numpy(bool))
    assert np.array_equal(far, t.range.to_numpy(bool))
    contact_w = wall <= 0
    contact_q = gap <= 0
    vis = ~lost
    fw = vis & (t.v.to_numpy() > 0.05)
    true_contact = contact_w | contact_q
    details = {}
    if engine == "gz":
        assert np.max(abs(np.diff(t.stamp) - 0.05)) < 1e-6
        assert t["returns"].sum() > 0 and t.commands.max() > 0
        cw = t.contact_wall.to_numpy(bool)
        cq = t.contact_target.to_numpy(bool)
        true_contact = cw | cq
        details = dict(
            ode_wall_ticks=cw.sum(),
            ode_target_ticks=cq.sum(),
            max_tilt_deg=np.rad2deg(np.maximum(abs(t["roll"]), abs(t.pitch))).max(),
            max_z=float(abs(t.z - 0.3).max()),
            scan_count=(t["returns"] > 0).sum(),
            command_count=t.commands.iloc[-1],
            ode_wall_first=first(cw),
            ode_target_first=first(cq),
        )
    bad = lost | true_contact
    runs = intervals(lost)
    times = np.asarray(ms).reshape(-1, 2)[:, 1]
    assert times.size > 0 and (times >= 0).all()
    m = dict(
        frames=len(t),
        visible_pct=100 * vis.mean(),
        lost_s=0.05 * lost.sum(),
        first_loss_s=first(lost),
        longest_s=0.05 * max([j - i for i, j in runs] + [0]),
        loss_events=len(runs),
        recovered=sum(j < len(t) for i, j in runs),
        occ_s=t.occ.sum() * 0.05,
        fov_s=fov.sum() * 0.05,
        far_s=far.sum() * 0.05,
        occ_only_s=0.05 * (t.occ.to_numpy(bool) & ~fov & ~far).sum(),
        fov_only_s=0.05 * (fov & ~t.occ.to_numpy(bool) & ~far).sum(),
        geometry_lost_s=(occ | fov | far).sum() * 0.05,
        occ_disagreement=(occ != t.occ.to_numpy(bool)).sum(),
        first_contact_s=first(true_contact),
        first_issue_s=first(bad),
        clean_s=0.05 * (~bad).sum(),
        wall_sat_min=wall.min(),
        wall_overlap_frames=contact_w.sum(),
        target_gap_min=gap.min(),
        target_overlap_frames=contact_q.sum(),
        min_target_wall=tw.min(),
        forward_s=0.05 * fw.sum(),
        reverse_s=0.05 * (t.v < -0.05).sum(),
        visible_deg=a[vis].mean(),
        fw_deg=a[fw].mean(),
        fw_p95=np.quantile(a[fw], 0.95),
        center15_pct=100 * (a[fw] <= 15).mean(),
        dist_mae=np.mean(abs(d[fw] - 2.175)),
        within90_s=0.05 * (vis & (a < 45)).sum(),
        excess_dv=int((abs(np.diff(t.v)) > 0.60001).sum()),
        excess_steer=int((abs(np.diff(t.steer)) > np.deg2rad(9.0001)).sum()),
        callbacks=len(times),
        p50_ms=np.median(times),
        p95_ms=np.quantile(times, 0.95),
        max_ms=times.max(),
        gt100=(times > 100).sum(),
        gt200=(times > 200).sum(),
        **details,
    )
    log = []
    for i, j in runs:
        log.append(
            dict(
                start_s=i * 0.05,
                end_s=j * 0.05,
                duration_s=0.05 * (j - i),
                recovered=j < len(t),
                cause="+".join(n for n in ("occ", "fov", "range") if t[n].iloc[i]),
                wall=wall[i],
                gap=gap[i],
                angle=a[i],
                distance=d[i],
                v=t.v.iloc[i],
                steer_deg=np.rad2deg(t.steer.iloc[i]),
            )
        )
    return m, log


def save(rows, name):
    pd.DataFrame(rows).to_csv(OUT / (name + ".csv"), index=False, float_format="%.9g")


def main(w):
    OUT.mkdir(exist_ok=True)
    records = []
    events = []
    data = {}
    dirs = []
    for path in sorted(w.iterdir()):
        if not (path / "elapsed.txt").is_file() or not path.name.split("_")[-1].isdigit():
            continue
        engine, case, method, rep = path.name.split("_")
        t = pd.read_csv(path / "trace.csv")
        source = np.loadtxt(path / "target.txt")
        with zipfile.ZipFile(HERE.parents[1] / "IA-Tracker/experiments/2026-12-18/traces.zip") as z:
            ref = np.loadtxt(io.BytesIO(z.read(("recorded" if case == "main" else case) + ".txt")))
        assert np.array_equal(source, ref)
        delta = t[["qx", "qy", "qyaw"]].to_numpy() - ref
        delta[:, 2] = np.angle(np.exp(1j * delta[:, 2]))
        assert np.max(abs(delta)) < 1e-6
        walls = np.loadtxt(w / ("2027.txt" if case == "main" else "2664.txt"))
        elapsed = float((path / "elapsed.txt").read_text())
        ms = np.loadtxt(path / "ms.csv", delimiter=",")
        meta = dict(engine=engine, case=case, method=method, rep=int(rep))
        r, e = metrics(t, ms, walls, engine)
        if (path / "planning.csv.brake").exists():
            r["brakes"] = pd.read_csv(path / "planning.csv.brake").trigger.sum()
        if (path / "planning.csv").exists():
            stats = pd.read_csv(path / "planning.csv")
            r.update(map95=stats.map_ms.quantile(0.95), age95=stats.age_ms.quantile(0.95))
        records.append(dict(**meta, **r, rtf=0.05 * len(t) / elapsed))
        events.extend(dict(**meta, **x) for x in e)
        data.setdefault((engine, case, rep), {})[method] = t
        dirs.append(path)
    pairs = []
    for (engine, case, rep), group in data.items():
        if len(group) < 2:
            continue
        for other in ["initial", "e7", "paperstop"]:
            if other not in group or "paper" not in group:
                continue
            t = group["paper"]
            u = group[other]
            both = (t.lost == 0) & (u.lost == 0) & (t.v > 0.05) & (u.v > 0.05)
            pairs.append(
                dict(
                    engine=engine,
                    case=case,
                    rep=rep,
                    ref_method=other,
                    common_forward_s=both.sum() * 0.05,
                    paper_deg=t.angle_deg[both].mean(),
                    ref_deg=u.angle_deg[both].mean(),
                    paper_only_visible_s=0.05 * ((t.lost == 0) & (u.lost == 1)).sum(),
                    ref_only_visible_s=0.05 * ((u.lost == 0) & (t.lost == 1)).sum(),
                )
            )
    save(records, "runs")
    save(events, "losses")
    save(pairs, "paired")
    df = pd.DataFrame(records)
    agg = (
        df.groupby(["engine", "case", "method"], as_index=False)
        .median(numeric_only=True)
        .drop(columns=["rep"])
    )
    agg["repeats"] = df.groupby(["engine", "case", "method"]).size().values
    save(agg, "median")
    print(
        agg[
            [
                "engine",
                "case",
                "method",
                "repeats",
                "lost_s",
                "occ_s",
                "fov_s",
                "first_contact_s",
                "fw_deg",
                "p95_ms",
                "rtf",
            ]
        ]
        .round(2)
        .to_string(index=False)
    )
    with zipfile.ZipFile(OUT / "traces.zip", "w", zipfile.ZIP_DEFLATED, compresslevel=5) as z:
        for path in dirs:
            for f in [
                "trace.csv",
                "ms.csv",
                "planning.csv",
                "planning.csv.brake",
                "elapsed.txt",
                "settings.yaml",
                "cores.txt",
            ]:
                if (path / f).exists():
                    z.write(path / f, path.name + "/" + f)
        for seed in ["2027", "2664"]:
            z.write(w / (seed + ".txt"), seed + ".txt")
            z.write(w / (seed + ".world"), seed + ".world")
        for case in set(df["case"]):
            path = next(d for d in dirs if d.name.split("_")[1] == case)
            z.write(path / "target.txt", case + ".txt")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
