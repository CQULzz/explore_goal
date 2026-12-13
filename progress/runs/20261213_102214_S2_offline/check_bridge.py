"""Offline test of the bridge's actual layer packing, without importing CUDA or ROS."""
from array import array as FloatArray
from pathlib import Path
import sys
import textwrap
from types import SimpleNamespace as Box
import numpy as np

source = (Path(sys.argv[1]) / 'tools/ht_cupy_bridge/cupy_to_ht.py').read_text()
compile(source, 'bridge', 'exec')
start = source.index('        result.layers = [f"ht_dir_')
pack = compile(textwrap.dedent(source[start:source.index('        # Receiving odometry', start)]),
               'pack', 'exec')
MultiArrayLayout = Float32MultiArray = MultiArrayDimension = Box
output_side = 4
support = physical_support = np.ones((4, 4), bool)
probabilities = np.ones((8, 4, 4))
occupied = ~support
observed = np.ones((54, 54), bool)
observed[25, 26] = False
inference_elevation = elevation = np.ones_like(observed, float)
elevation[26, 25] = np.nan
rejected = np.zeros_like(observed)
rejected[26, 26] = True
for holes in (False, True):
    for qualify in (False, True):
        self = Box(small_holes=holes, qualify_evidence=qualify)
        result = Box(data=[])
        inferred = np.zeros_like(observed)
        inferred[27, 25] = holes
        physical_exclusion = np.zeros_like(observed) if qualify else None
        if qualify:
            physical_exclusion[25, 27] = True
        exec(pack)
        layers = dict(zip(result.layers, (np.array(x.data).reshape(4, 4, order='F') for x in result.data)))
        assert len(layers) == len(result.layers) == 13 + holes + qualify
        assert ('ht_interpolated' in layers) == holes
        assert ('ht_uncertain_evidence' in layers) == qualify
        assert layers['ht_observation_valid'].all()
        m = layers['ht_measured_valid']
        assert m[0, 1] == m[1, 0] == m[1, 1] == 0
        assert m[2, 0] == 1 - holes and m[0, 2] == 1 - qualify
        assert m.sum() == 13 - holes - qualify
print('PASS bridge layer packing 4/4')
