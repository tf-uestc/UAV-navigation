"""Extension point only. No transport, arming or flight implementation."""

from abc import ABC, abstractmethod
from pathlib import Path

from navigation_core.interfaces import Action, PoseENU


class RealVehicle(ABC):
    out: Path

    @abstractmethod
    def pose(self) -> PoseENU:
        """Return a time-aligned local position after checking estimator health."""

    @abstractmethod
    def survey(self) -> None:
        """Publish calibrated RGB-D into out, rejecting stale or unsynchronized sensors."""

    @abstractmethod
    def execute(self, action: Action) -> None:
        """Require independent safety, authority and geofence checks before execution."""
