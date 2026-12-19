"""Shared settings read from data/config.json, so scripts do not hard-code them."""
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def load(path=None):
    cfg = json.load(open(path or ROOT / "data" / "config.json"))
    cfg["original_to_aligned"] = np.array(cfg["original_to_aligned"], dtype=float)
    return cfg
