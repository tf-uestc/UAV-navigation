"""A–G observation lifecycle shared by all platforms."""

import cv2

from navigation_core.interfaces import Camera
from navigation_core.policies import POLICIES, STRATEGIES
from navigation_core.policies.context import dump, read


class ObservationPolicy:
    """B–G revisit the first judged panorama once. Later sites provide their own new frames."""

    def __init__(self, name, camera: Camera, post=None):
        if name not in POLICIES:
            raise ValueError("Unknown visual policy")
        self.name = name
        self.camera = camera
        if post is not None:
            self.post = post
        self.previous = None

    def verify(self, folder, views, instruction, proposal=None, exact_relation=False, landmarks=()):
        from navigation_core.perception.verifier import check
        from navigation_core.exploration.frontiers import candidates

        if not STRATEGIES[self.name]["review"]:
            return check(
                folder,
                views,
                instruction,
                proposal=proposal,
                exact_relation=exact_relation,
                post=getattr(self, "post", None),
            )
        if self.name == "G":
            source = folder.name if folder.name.startswith("step-") else "initial"
            landmarks = [dict(m, source=source + "/view%d" % m["view"]) for m in landmarks]
            dump(folder / "policy-landmarks.json", landmarks)
        first = self.previous is None
        if not first:
            self.assert_new(views, self.previous)
        result = check(
            folder,
            views,
            instruction,
            exact_relation=exact_relation,
            proposal=proposal,
            interaction=(self.name, self.previous),
            proposal_only=first,
            post=getattr(self, "post", None),
        )
        self.previous = folder
        if not first:
            return result
        fresh = folder.with_name(folder.name + "-review")
        fresh.mkdir()
        try:
            self.camera.out = fresh
            self.camera.survey()
        finally:
            self.camera.out = folder
        fresh_views = read(fresh / "views.json")
        self.assert_new(fresh_views, folder)
        if "origin" in fresh_views:
            from navigation_core.exploration.grid import scaled_candidates

            _, canvas = scaled_candidates(fresh, [], [])
        else:
            _, canvas = candidates(fresh)
        cv2.imwrite(str(fresh / "map.png"), canvas)
        if self.name == "G":
            dump(fresh / "policy-landmarks.json", list(landmarks))
        result = check(
            fresh,
            fresh_views,
            instruction,
            exact_relation=exact_relation,
            interaction=(self.name, folder),
            post=getattr(self, "post", None),
        )
        dump(
            folder / "review.json",
            dict(source=folder.name, fresh=fresh.name, trigger="first_judged_panorama"),
        )
        self.previous = fresh
        return result

    @staticmethod
    def assert_new(views, prior):
        before = read(prior / "views.json")["frames"]
        if min(f["stamp"] for f in views["frames"]) <= max(f["stamp"] for f in before):
            raise ValueError("Verification requires newly acquired RGB-D frames")
