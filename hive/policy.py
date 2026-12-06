"""Optional research heuristics for peer updates, not flight safety rules."""
from __future__ import annotations

import math
from dataclasses import dataclass

from hive.consensus import MAX_ABS_VALUE, HiveNode


@dataclass(frozen=True)
class SelectivePolicy:
    """Gate blending until local observations exist and vectors roughly agree.

    The vector distance threshold assumes all dimensions have compatible units
    and scale. This naive rule cannot identify harmful but similar messages,
    nor does it prove that a differing message is wrong.
    """
    min_local_updates: int = 3
    max_rmse: float = 0.15

    def __post_init__(self) -> None:
        if type(self.min_local_updates) is not int or not 1 <= self.min_local_updates <= 1_000_000:
            raise ValueError("min_local_updates must be an integer in [1, 1000000]")
        if not math.isfinite(self.max_rmse) or not 0 <= self.max_rmse <= 2 * MAX_ABS_VALUE:
            raise ValueError("max_rmse must be finite and in [0, 2000000]")

    def accepts(self, node: HiveNode, peer_vector: list[float]) -> bool:
        if (not node.latent or len(node.latent) != len(peer_vector)
                or any(not math.isfinite(x) or abs(x) > MAX_ABS_VALUE for x in node.latent)
                or any(not math.isfinite(x) or abs(x) > MAX_ABS_VALUE for x in peer_vector)):
            raise ValueError("local and peer vectors must be finite, nonempty and have equal dimensions")
        if node.local_updates < self.min_local_updates:
            return False
        rmse = math.hypot(*(local - peer for local, peer in zip(node.latent, peer_vector))) / math.sqrt(len(peer_vector))
        return rmse <= self.max_rmse
