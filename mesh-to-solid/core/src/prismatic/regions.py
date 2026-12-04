"""Union-find over triangles: label edge-connected regions."""

import numpy as np


def connected_labels(count, pairs):
    """Label 0..k-1 for `count` items, joining each (i, j) in pairs. Labels follow first
    appearance, so results are stable for the same input."""
    if count == 0:
        return np.zeros(0, dtype=np.int64)
    parent = list(range(count))

    def find(i):
        root = i
        while parent[root] != root:
            root = parent[root]
        while parent[i] != root:
            parent[i], i = root, parent[i]
        return root

    if isinstance(pairs, np.ndarray):
        pairs = pairs.tolist()
    for i, j in pairs:
        ri, rj = find(i), find(j)
        if ri != rj:
            if ri < rj:
                parent[rj] = ri
            else:
                parent[ri] = rj
    roots = np.fromiter((find(i) for i in range(count)), dtype=np.int64, count=count)
    return np.unique(roots, return_inverse=True)[1].reshape(-1)


def group_indices(labels, count=None):
    """Group item indices by non-negative integer label in O(N log N) via argsort +
    searchsorted. Returns a list of length `count` (or max(labels) + 1) of int64 arrays."""
    labels = np.asarray(labels, dtype=np.int64).ravel()
    if len(labels) == 0:
        return [np.empty(0, dtype=np.int64) for _ in range(count or 0)]
    max_lab = int(labels.max())
    n = (max_lab + 1 if max_lab >= 0 else 0) if count is None else int(count)
    if n <= 0:
        return []
    order = np.argsort(labels, kind='stable')
    sorted_labels = labels[order]
    bounds = np.searchsorted(sorted_labels, np.arange(n + 1, dtype=np.int64))
    return [order[bounds[i]:bounds[i + 1]] for i in range(n)]

