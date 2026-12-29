"""All tables of the README and of results/TABLES.md, from the stored runs.

    python tables.py                       # results/raw -> results/TABLES.md
    python tables.py results/new           # your own runs (complete robots only), printed

Intervals: 95 %, cases and trainings drawn again 4000 times. "clear" = the interval of the difference pain - gentle does not contain 0."""
import json
import sys
from pathlib import Path

import numpy as np

from pain_policy.failures import NAMES

HERE = Path(__file__).resolve().parent
ROBOTS = dict(g1=("Unitree G1", "reinforcement learning"), h2=("Unitree H2", "reinforcement learning"), go1=("Unitree Go1", "reinforcement learning"), anymal_c=("ANYmal C", "reinforcement learning"),
              franka=("Franka Panda", "imitation learning"), kuka_iiwa14=("KUKA iiwa 14", "optimization-based control"))
METRICS = (("Distance to first failure, m", lambda x: x["metres"]), ("Mission success over 80 s, 0 to 1", lambda x: float(x["success"])), ("Time to first failure, s", lambda x: x["time"]),
           ("Tracking error", lambda x: np.nan if x["error"] is None else x["error"]))


def load(folder, robot):
    f = folder / f"{robot}.jsonl"
    return {(x["policy"], x["failure"], x["case"]): x for x in map(json.loads, f.read_text().splitlines())} if f.exists() else {}


def values(R, policies, f):
    """failure models x trainings x cases"""
    return np.array([[[f(R[p, k, i]) for i in range(24)] for p in policies] for k in NAMES])


def pains(R):
    return sorted({p for p, _, _ in R if p.startswith("pain")})


def tables(folder):
    out, main, rng = [], [], np.random.default_rng(0)
    for robot, (name, method) in ROBOTS.items():
        R = load(folder, robot)
        P = pains(R)
        need = [(p, k, i) for p in ("normal", "gentle", *P) for k in NAMES for i in range(24)]
        if not P or any(x not in R for x in need):
            if R:
                out.append(f"\n## {name}: not complete, {len(R)} runs\n")
            continue
        out.append(f"\n## {name}, {method}\n\n{len(R)} runs, " + ("a posture search with a price for pain, no training" if robot == "kuka_iiwa14" else f"{len(P)} trainings with pain, 1 each for normal and gentle") + "\n")
        c, t = rng.integers(24, size=(4000, 24)), rng.integers(len(P), size=(4000, len(P)))
        for title, f in METRICS:
            f = (lambda x, f=f: f(x) if x["time"] >= 10 else np.nan) if title.startswith("Tracking") and robot not in ("franka", "kuka_iiwa14") else f
            a, b, p = values(R, ["normal"], f), values(R, ["gentle"], f), values(R, P, f)
            n = 0 if "Time" in title else 1 if "Distance" in title else 2
            unit, k1 = (", mm from the place", 1000) if title.startswith("Tracking") and robot in ("franka", "kuka_iiwa14") else (", m/s", 1) if title.startswith("Tracking") else ("", 1)
            n = 1 if k1 == 1000 else 3 if unit else n
            out.append(f"\n**{title}{unit}**\n\n| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |\n|---|---|---|---|---|---|")
            for j, k in enumerate(NAMES):
                with np.errstate(all="ignore"):
                    d = np.array([np.nanmean(p[j][t[q]][:, c[q]]) - np.nanmean(b[j, 0, c[q]]) for q in range(4000)]) * k1
                    lo, hi = np.nanpercentile(d, [2.5, 97.5]) if np.isfinite(d).any() else (np.nan, np.nan)
                    m = [np.nanmean(x[j]) * k1 if np.isfinite(x[j]).any() else np.nan for x in (a, b, p)]
                out.append(f"| {NAMES[k]} | " + " | ".join("-" if x != x else f"{x:.{n}f}" for x in m) + (f" | {m[2] - m[1]:+.{n}f} ({lo:+.{n}f} to {hi:+.{n}f}) | {'clear' if lo > 0 or hi < 0 else ''} |" if lo == lo else " | - | |"))
            m = [np.nanmean([np.nanmean(x[j]) for j in range(8) if np.isfinite(x[j]).any()]) * k1 for x in (a, b, p)]
            more = ""
            if title.startswith(("Distance", "Mission", "Time")):
                r = np.array([p[:, t[q]][:, :, c[q]].mean() / b[:, :, c[q]].mean() for q in range(4000)])
                more = f"{p.mean() / b.mean():.2f} times as far as gentle ({np.percentile(r, 2.5):.2f} to {np.percentile(r, 97.5):.2f})" if title.startswith("Distance") else f"pain / gentle {p.mean() / b.mean():.2f} ({np.percentile(r, 2.5):.2f} to {np.percentile(r, 97.5):.2f})"
            out.append(f"| **Mean** | " + " | ".join(f"**{x:.{n}f}**" for x in m) + f" | {more} | |")
            if title.startswith("Distance"):
                n = 1 if m[2] < 20 else 0
                main.append(f"| {name} | {method} | {m[0]:.{n}f} | {m[1]:.{n}f} | **{m[2]:.{n}f}** |")
        if robot == "kuka_iiwa14" and all(("untold", k, i) in R for k in NAMES for i in range(24)):
            out.append(f"\nThe same search without the pain signal gets {np.mean([x['metres'] for (q, _, _), x in R.items() if q == 'untold']):.1f} m: it already avoids high loads, because it has a price for them.")
        out.append("\n**How the runs end, share of the runs**\n\n| | Weak joint fails | Another joint fails | " + ("Touches the table or itself" if robot in ("franka", "kuka_iiwa14") else "Falls") + " | Still working at the end |\n|---|---|---|---|---|")
        for label, q in (("Normal policy", ["normal"]), ("Always gentle", ["gentle"]), ("Pain policy", P)):
            X = [x for (p, _, _), x in R.items() if p in q]
            e = [2 if x["fell"] else 3 if x["broke"] is None else int(x["broke"] != x["joint"]) for x in X]
            out.append(f"| {label} | " + " | ".join(f"{e.count(z) / len(e):.2f}" for z in range(4)) + " |")
    head = ["# Results", "", "Simulation only. Made by `python tables.py` from the stored runs in `results/raw`. How the test works: `evaluate.py`.", "",
            "## All robots: distance to first failure, m, mean of the eight failure models", "", "| Robot | Method | Normal policy | Always gentle | Pain policy |", "|---|---|---|---|---|", *main]
    return "\n".join(head), "\n".join(out) + "\n"


if __name__ == "__main__":
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "results/raw"
    a, b = tables(folder)
    print(a if len(sys.argv) == 1 else a + "\n" + b)
    if len(sys.argv) == 1:
        (HERE / "results/TABLES.md").write_text(a + "\n" + b)
        print("\n-> results/TABLES.md")
