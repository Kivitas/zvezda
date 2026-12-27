"""TVAC-lite: orbit absorbed-heat profile replayed on the bench heater (plan.md 6.3).

``python -m zvezda.tvac --profile config/tvac/leo_default.yaml --source virtual`` (see docs/calibration.md).
"""
from .controller import NodeStatus, TvacController
from .profile import TvacProfile

__all__ = ["NodeStatus", "TvacController", "TvacProfile"]
