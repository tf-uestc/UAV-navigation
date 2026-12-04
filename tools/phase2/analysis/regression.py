"""Offline acceptance of unchanged warehouse behavior and measured room-map invariants."""
import argparse
import importlib.util
import json
import sys
import tempfile
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
from frontiers import candidates
from room_routes import KnownRoutes


def check(records):
    spec=importlib.util.spec_from_file_location("frozen_warehouse_frontiers",records/"baseline-src/tools/phase2/frontiers.py")
    frozen=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(frozen)
    comparisons={}
    for path in sorted((records.parent/"phase2").glob("set-*/start")):
        before,image1=frozen.candidates(path)
        after,image2=candidates(path)
        comparisons[path.parent.name]=before==after and np.array_equal(image1,image2)
    assert len(comparisons)>=4 and all(comparisons.values()),comparisons
    with tempfile.TemporaryDirectory() as tmp:
        tmp=Path(tmp)
        grid=np.ones((61,61),np.uint8)
        grid[:,32:34]=0
        clear=np.ones_like(grid,dtype=float)
        np.savez(tmp/"navigation-grid.npz",origin=[0.,0.],resolution=.1,known=grid,
                 clear=clear,seen=np.ones_like(grid),wall=1-grid)
        routes=KnownRoutes(tmp,(0,0))
        assert routes.route((-1.2,1)) and not routes.route((1.2,0))
        assert all(c["xy"][0]<.20 for c in routes.standoffs((-2.,0.)))
    fixtures={}
    for kind in ("single","dual","absent"):
        data=json.loads((records/("final-probe-"+kind)/"visibility.json").read_text())
        assert data["passed"]
        fixtures[kind]=data["passed"]
    print(json.dumps(dict(frozen_warehouse_pixel_and_site_equality=comparisons,
                          opaque_wall_route_rejected=True,physical_camera_fixtures=fixtures)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("records",type=Path)
    check(p.parse_args().records)
