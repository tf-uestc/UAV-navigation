"""Grade a completed Gazebo trial from the flight record, physical contacts and camera evidence."""
import argparse
import itertools
import json
import math
from pathlib import Path

from make_world import create


def occluded_at_start(mirror):
    scene=create(mirror=mirror,held_out=True).getroot().find("world")
    def xy(name):
        return tuple(map(float,scene.find(f"model[@name='{name}']").findtext("pose").split()[:2]))
    wall = xy("divider")
    target = xy("carton_shelf")
    # Conservative optical-center envelope around the takeoff pad and the full carton volume.
    cameras=itertools.product((.41,1.61),(.38,1.58),(.75,2.95))
    corners=list(itertools.product((target[0]-.39,target[0]+.39),(target[1]-.36,target[1]+.36),(0,.967)))
    crossings=[]
    for a in cameras:
        for b in corners:
            t=(wall[0]-a[0])/(b[0]-a[0])
            y,z=a[1]+t*(b[1]-a[1]),a[2]+t*(b[2]-a[2])
            crossings.append(0<t<1 and abs(y-wall[1])<1.625 and 0<z<3.3)
    return all(crossings)


def grade(folder):
    result=json.loads((folder/"run/flight.json").read_text())
    contacts=json.loads((folder/"physics-contacts.json").read_text())
    views=(json.loads((folder/"run/views.json").read_text())["frames"]
           if (folder/"run/views.json").exists() else [])
    rank=(json.loads((folder/"run/live-rank.json").read_text())
          if (folder/"run/live-rank.json").exists() else {})
    obs=json.loads((folder/"detections/observations.json").read_text())["rows"]
    layout=(folder/"layout.txt").read_text().strip() if (folder/"layout.txt").exists() else "right"
    side=-1 if layout=="right" else 1
    final=next((r for r in reversed(obs) if r.get("result",{}).get("status")=="SUCCEEDED"),None)
    distance=math.dist(result["final_xy"],result["estimate_xy"]) if "estimate_xy" in result else None
    checks=dict(start_occluded=occluded_at_start(mirror=side<0),
                distinct_views=len(views)==8 and len({round(v["pose"][3]/.2) for v in views})==8,
                start_drift_under_envelope=bool(views) and max(math.dist(views[0]["pose"][:2],v["pose"][:2]) for v in views)<.45,
                model_selected=bool(rank.get("parsed")) and rank["parsed"].get("site")==result.get("picked",{}).get("id"),
                correct_landmark_side=side*result.get("picked",{}).get("bearing",0)>0,
                observation_reached=result.get("move")==["DONE","destination_reached"],
                correct_target=result.get("object_error",float("inf"))<.85 and result["decoy_error"]>result["object_error"]+1.,
                fresh_frame=bool(final and final.get("exact_frame") and final.get("exact_depth")),
                visual_standoff=result.get("visual")==["DONE","observation_standoff_reached"] and distance is not None and abs(distance-2.4)<=.12,
                physics=contacts["passed"] and not contacts["iris_obstacle_contacts"],
                landing=result.get("grounded",False) and (folder/"ground.txt").exists())
    report=dict(passed=all(checks.values()),checks=checks,estimated_surface_standoff_m=distance,
                target_center_m=result.get("target_distance"),attempt=folder.name)
    (folder/"independent-grade.json").write_text(json.dumps(report,indent=2))
    print(json.dumps(report))
    return report["passed"]


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("folders",type=Path,nargs="+")
    passed=[grade(p) for p in ap.parse_args().folders]
    raise SystemExit(0 if all(passed) else 1)
