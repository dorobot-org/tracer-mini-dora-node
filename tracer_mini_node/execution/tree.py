"""Copies of JSON-like trees for the /2 runtime hot path.

copy.deepcopy was about a fifth of the chassis node's CPU on the frozen-rate loop
(Orin P4A diagnostics 7-9). The values copied here are JSON trees: dicts, lists,
str, int, float, bool and None. tree_copy returns an equal, independent copy with
the same key order; anything else falls back to copy.deepcopy. JSON trees never
share sub-objects, so deepcopy's identity memo is not needed.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/tree.py), unchanged.
"""
from copy import deepcopy

_ATOMS = (str, int, float, bool, type(None))


def tree_copy(value):
    t = type(value)
    if t is dict:
        return {k: tree_copy(v) for k, v in value.items()}
    if t is list:
        return [tree_copy(v) for v in value]
    if t in _ATOMS:
        return value
    return deepcopy(value)
