#!/usr/bin/env python3
"""Soal 3: statistik pemetaan dan plot lintasan /odom dari bags/mapping.bag di atas maps/map.pgm.

Pemakaian:
    rosrun eas_5022241019 plot_mapping_route.py [folder_keluaran]
Menghasilkan peta_pemetaan.png (peta saja) dan rute_pemetaan.png (peta + lintasan).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag
import rospkg
import yaml
from PIL import Image


def main():
    pkg = rospkg.RosPack().get_path("eas_5022241019")
    out_dir = sys.argv[1] if len(sys.argv) > 1 else os.getcwd()

    xs, ys, ts, vs = [], [], [], []
    with rosbag.Bag(os.path.join(pkg, "bags", "mapping.bag")) as bag:
        for _, msg, _ in bag.read_messages(topics=["/odom"]):
            p = msg.pose.pose.position
            xs.append(p.x)
            ys.append(p.y)
            ts.append(msg.header.stamp.to_sec())
            vs.append(msg.twist.twist.linear.x)
    xs, ys, vs = np.array(xs), np.array(ys), np.array(vs)
    moving = np.abs(vs) > 0.01
    print("Durasi            : %.1f s" % (ts[-1] - ts[0]))
    print("Jarak tempuh      : %.2f m" % np.sum(np.hypot(np.diff(xs), np.diff(ys))))
    print("v rata2 (bergerak): %.3f m/s, v maks: %.3f m/s" % (np.mean(np.abs(vs[moving])), np.max(np.abs(vs))))

    cfg = yaml.safe_load(open(os.path.join(pkg, "maps", "map.yaml")))
    img = np.array(Image.open(os.path.join(pkg, "maps", cfg["image"])))
    res = cfg["resolution"]
    ox, oy = cfg["origin"][:2]
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]
    known = np.argwhere(img != 205)
    (r0, c0), (r1, c1) = known.min(0), known.max(0)
    xlim = (ox + c0 * res - 0.5, ox + c1 * res + 0.5)
    ylim = (oy + (h - r1) * res - 0.5, oy + (h - r0) * res + 0.5)
    print("Luas area bebas   : %.1f m^2" % (np.sum(img > 250) * res * res))

    for with_route, name in ((False, "peta_pemetaan.png"), (True, "rute_pemetaan.png")):
        fig, ax = plt.subplots(figsize=(9, 6.5), dpi=150)
        ax.imshow(img, cmap="gray", extent=extent, vmin=0, vmax=255)
        if with_route:
            ax.plot(xs, ys, color="#1f77b4", lw=1.2, label="Lintasan robot (/odom)")
            ax.plot(xs[0], ys[0], "o", color="#2ca02c", ms=8, label="Titik awal")
            ax.plot(xs[-1], ys[-1], "s", color="#d62728", ms=7, label="Titik akhir")
            ax.legend(loc="lower center", fontsize=8, framealpha=0.9)
            # Label ruangan dari config/rooms.yaml
            rooms = yaml.safe_load(open(os.path.join(pkg, "config", "rooms.yaml")))["rooms"]
            for r in rooms:
                cx, cy = sum(r["x"]) / 2.0, sum(r["y"]) / 2.0
                if r["id"] in ("R1", "R2", "R3", "R4"):
                    cy = r["y"][1] - 0.8      # taruh label di bagian atas ruangan
                ax.text(cx, cy, r["id"], ha="center", va="center", fontsize=10, fontweight="bold",
                        color="#7f2704", bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#7f2704", alpha=0.85))
            ax.annotate("Pintu depan", xy=(0.9, -0.35), xytext=(0.9, -1.6), ha="center", fontsize=8,
                        arrowprops=dict(arrowstyle="->", color="black"))
        ax.set_xlim(xlim)
        ax.set_ylim(ylim)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_aspect("equal")
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, name))
        print("Tersimpan: %s" % os.path.join(out_dir, name))


if __name__ == "__main__":
    main()
