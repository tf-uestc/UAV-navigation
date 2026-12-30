"""Optional F17C synthetic challenge. No file paths, scene labels or simulator I/O."""
import argparse
from collections import Counter
from itertools import product
import json
from time import perf_counter

import cv2
import numpy as np

from .test_contour_lidar import _irregular, _measure, _scene, _tilted


def _experiment(name, samples):
    outcomes = Counter()
    elapsed = []
    for view, photo in samples:
        start = perf_counter()
        value, proof = _measure(view, photo)
        elapsed.append(1.e3*(perf_counter()-start))
        outcomes[proof["decision"]] += 1
        if value.surface_enu is not None:
            raw = view.scans[-1].points_enu[proof["selected_row"]]
            if tuple(raw) != value.surface_enu:
                raise AssertionError("non-physical coordinate")
    billing = dict(name=name, count=len(elapsed), decisions=outcomes,
                   median_ms=round(np.median(elapsed), 2), p95_ms=round(np.percentile(elapsed, 95), 2))
    print(json.dumps(billing, sort_keys=True, allow_nan=False), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--stress", action="store_true",
                        help="Also run slope/curvature and irregular sampling challenges.")
    args = parser.parse_args(argv)
    cv2.setNumThreads(1)
    cases = ("relief", "hetero", "faint", "same", "clipped", "tight", "poster", "fold", "ramp",
             "two", "layer", "stripe", "parallel", "sparse", "thread", "reverse", "one_side",
             "shifted", "noise")
    for case in cases:
        _experiment(case, (_scene(case, seed) for seed in range(12)))
    if args.stress:
        axes = product(range(4), (5, 7, 10), (.017, .032, None), (.18, .42, .75))
        _experiment("slanted", (_tilted(*a) for a in axes))
        for period in (2, 3, 4):
            tilt = product(range(2), (5, 7, 10), (.017, .032, None), (.18, .42), [period],
                           range(4), range(period))
            _experiment("period_"+str(period), (_tilted(*a) for a in tilt))
        for offset in (0., .18, .42):
            off = product(range(4), (5, 7, 10), [offset], (.12, .19, .25), (2, 3, 4),
                          (0, 1, 2), (.017, None))
            _experiment("irregular_"+str(offset), (_irregular(*a) for a in off))


if __name__ == "__main__":
    main()
