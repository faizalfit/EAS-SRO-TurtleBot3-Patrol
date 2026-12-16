#!/usr/bin/env python3
"""Simpan peta /map ke maps/map.pgm dan maps/map.yaml di package eas_5022241019."""
import os
import subprocess
import sys

import rospkg


def main():
    pkg_path = rospkg.RosPack().get_path("eas_5022241019")
    maps_dir = os.path.join(pkg_path, "maps")
    os.makedirs(maps_dir, exist_ok=True)
    out = os.path.join(maps_dir, "map")
    print("[save_map] Menyimpan peta ke %s.{pgm,yaml}" % out)
    rc = subprocess.call(["rosrun", "map_server", "map_saver", "-f", out])
    sys.exit(rc)


if __name__ == "__main__":
    main()
