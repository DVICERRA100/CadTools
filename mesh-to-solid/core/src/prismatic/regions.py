"""Union-find over triangles: label edge-connected regions."""

import numpy as np


def connected_labels(count, pairs):
    """Label 0..k-1 for `count` items, joining each (i, j) in pairs. Labels follow first
    appearance, so results are stable for the same input."""
    parent = np.arange(count)

    def find(i):
        root = i
        while parent[root] != root:
            root = parent[root]
        while parent[i] != root:
            parent[i], i = root, parent[i]
        return root

    for i, j in pairs:
        ri, rj = find(i), find(j)
        if ri != rj:
            parent[max(ri, rj)] = min(ri, rj)
    roots = np.array([find(i) for i in range(count)])
    return np.unique(roots, return_inverse=True)[1].reshape(-1)
