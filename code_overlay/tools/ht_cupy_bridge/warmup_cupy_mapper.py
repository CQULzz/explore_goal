#!/usr/bin/env python3
"""Warm the installed CuPy rolling map before the simulation node accepts scans."""
from copy import deepcopy
import json
import os
from pathlib import Path
import time

import numpy as np


# Relative offsets in cells. Stationary startup skips roll/pad entirely. Exercise
# both signs of both slices, all quadrant combinations and multi-cell padding.
SHIFTS = ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1),
          (1, 1), (-1, -1), (-1, 1), (1, -1), (3, -2), (-3, 2))


def warmup(factory, param, synchronize):
    """Use real config, dtypes, layers and kernels, with no live buffers or TF."""
    start = time.monotonic()
    scratch = factory(deepcopy(param))
    step = float(scratch.resolution)
    if not np.isfinite(step) or step <= 0 or scratch.cell_n < 4:
        raise ValueError("Invalid rolling map geometry")
    pos = np.zeros(3, dtype=np.float32)
    rotation = np.eye(3, dtype=np.float32)
    synchronize()
    before = time.monotonic()
    for x, y in SHIFTS:
        pos[0] += x * step
        pos[1] += y * step
        scratch.move_to(pos.copy(), rotation)
    synchronize()
    end = time.monotonic()
    return dict(cell_n=int(scratch.cell_n), resolution=step, offsets_cells=SHIFTS,
                shift_s=end-before, warmup_s=end-start)


def run_mapper(mapper, entry, synchronize):
    """Keep the package's ROS node, executor and shutdown behavior unchanged."""
    original = mapper.ElevationMap

    def create(param):
        report = warmup(original, param, synchronize)
        # A second constructor creates the real map. clear() would retain pose
        # and omit some layer initialization on supported mapper versions.
        live = original(param)
        report.update(pid=os.getpid(), completed_wall_s=time.time())
        if path := os.environ.get("CUPY_WARMUP_REPORT"):
            with Path(path).open('x', encoding='utf-8') as stream:
                json.dump(report, stream)
                stream.write('\n')
        print("CUPY_XY_WARMUP", json.dumps(report), flush=True)
        return live

    mapper.ElevationMap = create
    try:
        entry()
    finally:
        mapper.ElevationMap = original


def main():
    import cupy as cp
    from elevation_mapping_cupy import elevation_mapping_ros as mapper

    entry = mapper.main
    if os.environ.get('HT_PROFILE_CUPY') == '1':
        from profile_cupy_runtime import main as entry
    run_mapper(mapper, entry, cp.cuda.runtime.deviceSynchronize)


if __name__ == "__main__":
    main()
