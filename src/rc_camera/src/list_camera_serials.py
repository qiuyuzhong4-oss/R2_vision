#!/usr/bin/env python3

import sys
from pathlib import Path

_here = Path(__file__).resolve()
for _candidate in (_here.parent, _here.parents[1] / 'driver'):
    if str(_candidate) not in sys.path:
        sys.path.insert(0, str(_candidate))

from realsense_camera import HAS_REALSENSE, list_realsense_devices


def main():
    if not HAS_REALSENSE:
        print("pyrealsense2 is not available")
        return 1
    devices = list_realsense_devices()
    if not devices:
        print("no RealSense device detected")
        return 1
    for idx, dev in enumerate(devices):
        print(
            f"[{idx}] serial={dev['serial']} name={dev['name']} "
            f"firmware={dev['firmware']} product_id={dev['product_id']}"
        )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
