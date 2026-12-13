from __future__ import annotations

from typing import List, Optional

import numpy as np
import numpy.typing as npt
from scipy.spatial import cKDTree

from .models import Team


class SpatialIndex:
    def __init__(self) -> None:
        self.active_ids = np.empty(0, dtype=np.int32)
        self.tree: Optional[cKDTree] = None

    def rebuild(self, positions: npt.NDArray[np.float64], active: npt.NDArray[np.bool_]) -> None:
        self.active_ids = np.flatnonzero(active).astype(np.int32)
        self.tree = cKDTree(positions[self.active_ids]) if self.active_ids.size else None

    def query(
        self,
        positions: npt.NDArray[np.float64],
        agent_id: int,
        radius_m: float,
        teams: Optional[npt.NDArray[np.int8]] = None,
        team: Optional[Team] = None,
    ) -> npt.NDArray[np.int32]:
        if self.tree is None:
            return np.empty(0, dtype=np.int32)
        local_ids = self.tree.query_ball_point(positions[agent_id], radius_m)
        ids = self.active_ids[np.asarray(local_ids, dtype=np.int32)]
        ids = ids[ids != agent_id]
        if teams is not None and team is not None:
            ids = ids[teams[ids] == team]
        return ids

    def query_all(self, positions: npt.NDArray[np.float64], radius_m: float) -> List[npt.NDArray[np.int32]]:
        if self.tree is None:
            return [np.empty(0, dtype=np.int32) for _ in range(positions.shape[0])]
        local_neighbors = self.tree.query_ball_point(positions, radius_m, workers=-1)
        result: List[npt.NDArray[np.int32]] = []
        for agent_id, local_ids in enumerate(local_neighbors):
            ids = self.active_ids[np.asarray(local_ids, dtype=np.int32)]
            result.append(ids[ids != agent_id])
        return result
