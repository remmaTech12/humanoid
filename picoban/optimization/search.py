"""Seeded cross-entropy search and paired CPU confirmation."""

import argparse
import csv
import json
from multiprocessing import get_context
from pathlib import Path

import mujoco as mj
import numpy as np

from model import HIGH, LOW, NOM, SIGMA, SPACE, build, cases, design
from reference import evaluate


def cpu(pool, xs, conditions, retry=False):
    # Small chunks keep all cores busy even for paired confirmation.
    jobs = [
        (x, conditions[j : j + 4], retry)
        for x in xs
        for j in range(0, len(conditions), 4)
    ]
    return np.concatenate(pool.map(evaluate, jobs, chunksize=1)).reshape(
        len(xs), len(conditions), 3
    )


def score(rates):
    back, front = rates[:, :2].T
    return back + 0.5 * front - 2 * np.maximum(0, 0.95 - front)


def optimize(args, pool):
    rng = np.random.default_rng(args.seed)
    active = np.array(
        [
            args.group == "all"
            or args.group == "design"
            and i < 7
            or args.group == "motion"
            and i >= 7
            or k in args.group.split(",")
            for i, k in enumerate(SPACE)
        ]
    )
    if (
        args.group not in ("all", "design", "motion")
        and not set(args.group.split(",")) <= SPACE.keys()
    ):
        raise ValueError(
            f"Unknown group. Choose all, design, motion or names in {list(SPACE)}"
        )
    batch = None
    if args.device != "cpu":
        from batch import Batch

        batch = Batch(
            "cpu" if args.device == "warp-cpu" else "cuda", args.pop, args.trials
        )
    mean = NOM.copy()
    std = SIGMA * active
    archive = [NOM]
    with (args.out / "search.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["generation", "score", "back_screen", "front_screen", *SPACE])
        for gen in range(args.generations):
            xs = np.clip(rng.normal(mean, std, (args.pop, len(mean))), LOW, HIGH)
            xs[0] = NOM
            xs[1] = archive[-1]
            conditions = cases(args.seed + gen, args.trials)
            rates = (
                batch.run(xs, conditions)
                if batch
                else cpu(pool, xs, conditions).mean(1)[:, :2]
            )
            scores = score(rates)
            for x, s, r in zip(xs, scores, rates):
                writer.writerow([gen, s, *r, *x])
            f.flush()
            # Random ordering for ties on small samples.
            order = np.lexsort((rng.random(len(xs)), -scores))
            elite = xs[order[: max(2, len(xs) // 5)]]
            mean = 0.35 * mean + 0.65 * elite.mean(0)
            std = np.maximum(0.1 * SIGMA * active, 0.35 * std + 0.65 * elite.std(0))
            archive.extend([elite[1], elite[0]])
            print("generation", gen + 1, "best screen", rates[order[0]], flush=True)
    return np.unique(archive, axis=0)


def confirm(args, pool, archive):
    # Choose once, before generating the independent test conditions.
    rates = cpu(pool, archive, cases(args.seed + 100000, args.select)).mean(1)
    order = np.lexsort((np.sum(((archive - NOM) / SIGMA) ** 2, axis=1), -score(rates)))
    with (args.out / "selection.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(["back", "front", *SPACE])
        for j in order:
            w.writerow([*rates[j, :2], *archive[j]])
    chosen = archive[order[0]]
    xs = [NOM, chosen]
    if args.replay:
        grid = np.random.default_rng(1802632).uniform(
            [0.75, 4.56], [0.95, 5.04], (200, 2)
        )
        conditions = [(*pair, 974200 + j) for j, pair in enumerate(grid)]
        xs = [NOM]
    else:
        conditions = cases(args.seed + 200000, args.test)
    results = cpu(pool, xs, conditions, True)
    report = {"args": vars(args), "mujoco": mj.__version__, "n": len(conditions)}
    with (args.out / "test.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "model",
                "friction",
                "kp",
                "noise_seed",
                "direct",
                "prone",
                "retry_included",
            ]
        )
        for name, x, rows in zip(["baseline", "selected"], xs, results):
            for c, row in zip(conditions, rows):
                w.writerow([name, *c, *row])
            m, p = build(x)
            d = mj.MjData(m)
            mj.mj_forward(m, d)
            report[name] = dict(
                parameters=dict(zip(SPACE, x)),
                mass_g=1000 * m.body_mass.sum(),
                standing_com_mm=(1000 * d.subtree_com[1]).tolist(),
                successes=dict(
                    zip(["direct", "prone", "retry_included"], rows.sum(0).tolist())
                ),
            )
            print(name, report[name]["successes"], "/", len(rows))
            (args.out / f"{name}.xml").write_text(design(x))
            np.savez_compressed(args.out / f"{name}.npz", **p)
    (args.out / "report.json").write_text(
        json.dumps(report, default=str, indent=2) + "\n"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", choices=["cpu", "cuda", "warp-cpu"], default="cuda")
    for key, val in dict(
        pop=32, trials=8, generations=10, select=24, test=200, workers=6, seed=421
    ).items():
        ap.add_argument("--" + key, type=int, default=val)
    ap.add_argument("--group", default="all")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument(
        "--replay", action="store_true", help="Only reproduce original 200 CPU trials"
    )
    a = ap.parse_args()
    if (
        a.pop < 4
        or min(a.trials, a.generations, a.select, a.test, a.workers) < 1
        or a.seed < 0
        or a.generations >= 100000
    ):
        ap.error("pop >=4, seed >=0, generations 1..99999, other counts positive")
    a.out.mkdir(parents=True, exist_ok=False)
    with get_context("spawn").Pool(a.workers) as pool:
        archive = np.array([NOM]) if a.replay else optimize(a, pool)
        confirm(a, pool, archive)


if __name__ == "__main__":
    main()
