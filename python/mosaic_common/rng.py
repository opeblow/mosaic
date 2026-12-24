"""Deterministic seeded RNG streams."""

from __future__ import annotations

import numpy as np


class SeededRNG:
    """Named, independent RNG streams derived from a master seed.

    Each stream name produces the same sequence regardless of the order in which
    other streams are created, provided names are unique per module instance.
    """

    def __init__(self, seed: int) -> None:
        self._seed = int(seed)
        self._root = np.random.SeedSequence(self._seed)
        self._streams: dict[str, np.random.Generator] = {}

    @property
    def seed(self) -> int:
        return self._seed

    def stream(self, name: str) -> np.random.Generator:
        if name not in self._streams:
            key = int.from_bytes(hashlib_name(name), "little")
            child = np.random.SeedSequence([self._seed, key], spawn_key=(0,))
            self._streams[name] = np.random.default_rng(child)
        return self._streams[name]

    def reset(self) -> None:
        self._root = np.random.SeedSequence(self._seed)
        self._streams.clear()


def hashlib_name(name: str) -> bytes:
    import hashlib

    return hashlib.blake2b(name.encode("utf-8"), digest_size=8).digest()
