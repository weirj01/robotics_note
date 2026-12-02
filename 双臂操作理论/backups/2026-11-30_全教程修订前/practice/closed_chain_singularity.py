"""Chapter 6.6: compare smoothing with/without cooperative singularity soft cost."""

import json
from pathlib import Path
import numpy as np
from closed_chain_planning import lift, valid, optimize, cooperative_sigma, dense_path


def run():
    poses = [[0.09, 0.68, -0.95], [0.10, 0.70, -1.0], [0.11, 0.68, -0.95]]
    path = np.array([lift(np.asarray(p)) for p in poses])
    assert all(valid(q) for q in path) and dense_path(path) is not None
    outputs = {}
    for weight in [0.0, 100.0]:
        nodes, dense, history = optimize(path, iters=12, sigma_weight=weight, sigma_safe=0.3)
        assert dense is not None and all(valid(q) for q in dense)
        assert all(np.diff(history) < 0)
        outputs[str(weight)] = dict(
            initial_middle_sigma=float(cooperative_sigma(path[1])),
            final_middle_sigma=float(cooperative_sigma(nodes[1])),
            fixed_endpoint_sigma=[float(cooperative_sigma(nodes[i])) for i in [0, -1]],
            cost_history=history,
        )
    assert outputs["100.0"]["final_middle_sigma"] > outputs["0.0"]["final_middle_sigma"] + 0.02
    return dict(
        model="planar_pin_grasp",
        length_scale_m=0.5,
        sigma_safe=0.3,
        task="improve movable middle node; endpoints fixed",
        results=outputs,
        continuous_singularity_avoidance_certified=False,
    )


if __name__ == "__main__":
    result = run()
    out = Path(__file__).resolve().parent / "results/03_closed_chain_singularity.json"
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))
