"""MOSAIC exception hierarchy."""

from __future__ import annotations


class MosaicError(Exception):
    """Base exception for MOSAIC."""


class ConfigError(MosaicError):
    """Invalid configuration."""


class SchemaValidationError(MosaicError):
    """Payload failed schema validation."""


class GroundTruthIsolationError(MosaicError):
    """Ground truth reached a module that must not observe it."""
