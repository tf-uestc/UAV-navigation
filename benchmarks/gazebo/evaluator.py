"""Warehouse post-flight evaluation. Never pass point() to search."""

import math


def score_warehouse(summary, point, trace, mission, phase, position):
    iris = point("iris_depth_camera")
    shelf, table = point("carton_shelf"), point("carton_table")
    dist = math.dist(iris, shelf)
    summary.update(final_xy=iris, target_distance=dist, decoy_distance=math.dist(iris, table))
    # Compare reported target in map coordinates to both Gazebo poses, using
    # local odometry/current Gazebo translation only for this truth check.
    obs = [
        d
        for _, lab, d in trace
        if lab == "detect_result"
        and d.get("mission_id") == mission
        and d.get("status") == "SUCCEEDED"
        and d.get("point") is not None
    ]
    if obs:
        pt = obs[-1]["point"]
        actual = position()
        estimated = (iris[0] + pt[0] - actual[0], iris[1] + pt[1] - actual[1])
        summary.update(
            estimate_xy=estimated,
            object_error=math.dist(estimated, shelf),
            decoy_error=math.dist(estimated, table),
        )
    summary["found"] = (
        phase["phase"] == "DONE" and summary.get("object_error", 99) < 0.85 and abs(dist - 2.4) < 0.85
    )
