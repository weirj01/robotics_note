"""Two search variants, same teaching scene and 30 seeds; no robot performance claim."""

from pathlib import Path
from time import perf_counter
import json
import platform
import numpy as np
import scipy
from closed_chain_planning import lift, valid, plan, chain, distances


def run(output_dir, seeds=range(30), max_iter=800):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    start = lift(np.array([0.06283879, 0.44643266, 0.89104289]))
    goal = lift(np.array([0.18920309, 0.34068931, -1.73061749]))
    groups, saved_paths = {}, {}
    for tangent in [False, True]:
        name = "tangent" if tangent else "ambient"
        runs = []
        for seed in seeds:
            begin = perf_counter()
            path, iterations = plan(start, goal, seed=int(seed), max_iter=max_iter, tangent=tangent)
            elapsed = perf_counter() - begin
            row = dict(
                seed=int(seed),
                elapsed_s=elapsed,
                iterations=iterations,
                status="TIMEOUT" if path is None else "SUCCESS",
            )
            if path is not None:
                assert all(valid(q) for q in path)
                row.update(
                    nodes=len(path),
                    length_rad=float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
                    max_closure_m=float(max(abs(chain(q)[0]) for q in path)),
                    min_distance_m=float(min(np.min(distances(q)) for q in path)),
                )
                saved_paths[f"{name}_{seed}"] = path
            runs.append(row)
        successful = [row["elapsed_s"] for row in runs if row["status"] == "SUCCESS"]
        groups[name] = dict(
            runs=runs,
            successes=len(successful),
            attempts=len(runs),
            success_rate=len(successful) / len(runs),
            successful_time_p50_s=float(np.median(successful)) if successful else None,
            successful_time_p95_s=float(np.percentile(successful, 95)) if successful else None,
            failures=[row for row in runs if row["status"] != "SUCCESS"],
        )
    report = dict(
        model="planar_pin_grasp",
        max_iter=max_iter,
        groups=groups,
        environment=dict(
            python=platform.python_version(), numpy=np.__version__, scipy=scipy.__version__
        ),
        scope="single scene, two prediction variants, sampled validation; no Atlas/TB or industrial performance claim",
    )
    np.savez_compressed(output_dir / "03_closed_chain_benchmark_paths.npz", **saved_paths)
    (output_dir / "03_closed_chain_benchmark.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    )
    return {
        name: {k: v for k, v in group.items() if k not in ["runs", "failures"]}
        for name, group in groups.items()
    }


if __name__ == "__main__":
    print(json.dumps(run(Path(__file__).resolve().parent / "results"), indent=2))
