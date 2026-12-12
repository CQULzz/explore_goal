#!/usr/bin/env python3
"""Optional independent check of the C++ masks using OpenCV's dilation."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("masks", type=Path)
    cases = json.loads(parser.parse_args().masks.read_text(encoding="utf-8"))
    checked = mismatches = 0
    for case in cases:
        res, radius = case["resolution"], case["radius"]
        cells = math.ceil(radius / res) + 1
        y, x = np.mgrid[-cells:cells + 1, -cells:cells + 1]
        kernel = (np.hypot(x * res, y * res) <= radius + math.sqrt(2) * res).astype("uint8")
        shape = (case["rows"], case["cols"])
        source, actual = (np.frombuffer(case[key].encode("ascii"), dtype="uint8").reshape(shape)
                          - ord("0") for key in ("source", "actual"))
        expected = cv2.dilate(source, kernel, borderType=cv2.BORDER_CONSTANT,
                              borderValue=int(case["layer"] == -1))
        checked += actual.size
        mismatches += int(np.count_nonzero(expected != actual))
    print(json.dumps({"opencv": cv2.__version__, "layers": len(cases),
                      "checked_cells": checked, "mismatches": mismatches}))
    return 0 if checked > 0 and mismatches == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
