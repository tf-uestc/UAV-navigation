"""Research only. A veto for discrete landings on the edge of observed space."""
import numpy as np

from navigation_core.exploration.adaptive import Adaptive


def landing_support(grid, commands, poses):
    """Count unsupported cells at each forward endpoint. This never authorises motion."""
    if len(poses) != len(commands)+1:
        raise ValueError("expected origin and one pose per command")
    result = []
    for i, cmd in enumerate(commands):
        if cmd != "forward":
            continue
        x, y = grid.cell(poses[i+1])
        if not (grid.inside((x-1,y-1)) and grid.inside((x+1,y+1))):
            result.append(9)
            continue
        region = np.s_[y-1:y+2,x-1:x+2]
        measured = grid.seen[region] & ~grid.wall[region]
        result.append(9-int(np.count_nonzero(measured)))
    if not result:
        raise ValueError("candidate has no forward stride")
    return result


class FootprintRecovery(Adaptive):
    """B12 veto for synthetic and offline tests only. The online CLI is unchanged."""
    def __init__(self,preview):
        super().__init__("B9","discrete",preview)
        self.name = "B12"
        self.vetoes = 0

    def evaluate(self, grid, origin, options, memory, preference, remaining, index, recovery):
        rows = super().evaluate(grid,origin,options,memory,preference,remaining,index,recovery)
        for row in rows:
            if not row["feasible"]:
                continue
            cmd,poses = self.preview(origin,row["route"])
            if cmd != row["actions"]:
                raise ValueError("inconsistent preview")
            missing = landing_support(grid,cmd,poses)
            row["unsupported"] = missing
            if any(missing):
                row.update(feasible=False,reason="unsupported_landing",score=None)
                self.vetoes += 1
        return rows
