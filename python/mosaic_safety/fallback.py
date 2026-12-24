"""Fallback policy helpers for safety monitor outputs."""

from mosaic_common import FallbackMode


def mode_severity(mode: FallbackMode) -> int:
    order = {
        FallbackMode.NORMAL: 0,
        FallbackMode.CAUTION: 1,
        FallbackMode.DEGRADED: 2,
        FallbackMode.EMERGENCY_STOP: 3,
    }
    return order[mode]
