#!/usr/bin/env python3
"""Soal 5: analisis pose dari bags/mission.bag.

a) Konversi quaternion -> yaw secara manual dibandingkan dengan tf.transformations.euler_from_quaternion
   pada beberapa sampel /odom (tabel_yaw.csv).
b) Perbandingan pose /odom dan /amcl_pose (tabel_odom_amcl.csv) serta plot lintasan dengan panah arah
   di atas peta Soal 3 (lintasan_pose.png) dan grafik selisih terhadap waktu (selisih_pose.png).

Catatan: pada simulasi Gazebo, plugin diff drive TurtleBot3 memakai odometrySource=world sehingga /odom
tidak memiliki drift. Untuk memperlihatkan drift odometri, ditambahkan lintasan dead-reckoning yang dihitung
hanya dari integrasi /cmd_vel tanpa koreksi apa pun.

Pemakaian:
    rosrun eas_5022241019 pose_analysis.py [folder_keluaran] [path_bag]
"""
import csv
import math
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
from tf.transformations import euler_from_quaternion


def yaw_manual(qx, qy, qz, qw):
    """Yaw (rotasi terhadap sumbu z) dari quaternion, hasil penurunan pada laporan Bab 5.1."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def wrap(a):
    """Normalisasi sudut ke rentang (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def read_bag(path):
    odom, amcl, cmd, corr = [], [], [], []
    with rosbag.Bag(path) as bag:
        for topic, msg, t in bag.read_messages(topics=["/odom", "/amcl_pose", "/cmd_vel", "/tf"]):
            if topic == "/odom":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                odom.append((msg.header.stamp.to_sec(), p.x, p.y, q.x, q.y, q.z, q.w))
            elif topic == "/amcl_pose":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                amcl.append((msg.header.stamp.to_sec(), p.x, p.y, q.x, q.y, q.z, q.w))
            elif topic == "/cmd_vel":
                cmd.append((t.to_sec(), msg.linear.x, msg.angular.z))
            else:
                for tr in msg.transforms:
                    if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                        v, q = tr.transform.translation, tr.transform.rotation
                        corr.append((tr.header.stamp.to_sec(), v.x, v.y, yaw_manual(q.x, q.y, q.z, q.w)))
    return np.array(odom), np.array(amcl), np.array(cmd), np.array(corr)


def dead_reckoning(odom, cmd):
    """Integrasi /cmd_vel (zero-order hold) mulai dari pose /odom pertama, tanpa koreksi."""
    t0, x, y = odom[0, 0], odom[0, 1], odom[0, 2]
    th = yaw_manual(*odom[0, 3:7])
    out = [(t0, x, y, th)]
    v = w = 0.0
    t_prev = t0
    for tc, vc, wc in cmd:
        if tc < t0:
            continue
        dt = tc - t_prev
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th = wrap(th + w * dt)
        out.append((tc, x, y, th))
        v, w, t_prev = vc, wc, tc
    dt = odom[-1, 0] - t_prev
    out.append((odom[-1, 0], x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, wrap(th + w * dt)))
    return np.array(out)


def nearest(arr, t):
    return arr[np.argmin(np.abs(arr[:, 0] - t))]


def main():
    pkg = rospkg.RosPack().get_path("eas_5022241019")
    out_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(pkg, "results")
    bag_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(pkg, "bags", "mission.bag")
    os.makedirs(out_dir, exist_ok=True)

    odom, amcl, cmd, corr = read_bag(bag_path)
    t0 = odom[0, 0]
    # /amcl_pose bersifat latched: pesan pose awal (dari sebelum rekaman dimulai) ikut terekam dengan stempel
    # waktu lama. Pesan tersebut dibuang agar perbandingan hanya memakai data selama rekaman.
    n_old = int(np.sum(amcl[:, 0] < t0 - 1.0))
    amcl = amcl[amcl[:, 0] >= t0 - 1.0]
    corr = corr[corr[:, 0] >= t0 - 1.0]
    if n_old:
        print("Dibuang %d pesan /amcl_pose dengan stempel waktu sebelum rekaman" % n_old)
    odom_yaw = np.array([yaw_manual(*r[3:7]) for r in odom])
    amcl_yaw = np.array([yaw_manual(*r[3:7]) for r in amcl])
    print("Sampel: /odom %d, /amcl_pose %d, /cmd_vel %d, tf map->odom %d" % (len(odom), len(amcl), len(cmd), len(corr)))

    # ---------------- a) yaw manual vs euler_from_quaternion ----------------
    # Sampel dipilih otomatis agar sudut yaw beragam: menghadap +y, -y, +x, -x (dekat +-pi), dan diagonal.
    targets = [math.pi / 2, -math.pi / 2, 0.0, math.pi, -3 * math.pi / 4]
    rows_a = []
    for tg in targets:
        i = int(np.argmin([abs(wrap(a - tg)) for a in odom_yaw]))
        t, _, _, qx, qy, qz, qw = odom[i]
        th_m = yaw_manual(qx, qy, qz, qw)
        th_tf = euler_from_quaternion([qx, qy, qz, qw])[2]
        rows_a.append((t - t0, qx, qy, qz, qw, th_m, th_tf, abs(th_m - th_tf)))
    rows_a.sort()
    with open(os.path.join(out_dir, "tabel_yaw.csv"), "w") as f:
        wcsv = csv.writer(f)
        wcsv.writerow(["t_s", "qx", "qy", "qz", "qw", "yaw_manual_rad", "yaw_tf_rad", "selisih_rad"])
        for r in rows_a:
            wcsv.writerow(["%.2f" % r[0]] + ["%.6f" % v for v in r[1:5]] + ["%.6f" % r[5], "%.6f" % r[6], "%.2e" % r[7]])
    print("\n[a] yaw manual vs euler_from_quaternion")
    for r in rows_a:
        print("  t=%7.2f s  q=(%.4f, %.4f, %.4f, %.4f)  manual=%+.6f  tf=%+.6f  selisih=%.1e" % r)

    # ---------------- b) /odom vs /amcl_pose ----------------
    d_pos, d_yaw = [], []
    for r, ya in zip(amcl, amcl_yaw):
        o = nearest(odom, r[0])
        d_pos.append(math.hypot(r[1] - o[1], r[2] - o[2]))
        d_yaw.append(wrap(ya - yaw_manual(*o[3:7])))
    d_pos, d_yaw = np.array(d_pos), np.array(d_yaw)

    rows_b = []
    for ts in np.arange(0, odom[-1, 0] - t0, 60.0):
        r = nearest(amcl, t0 + ts)
        k = int(np.argmin(np.abs(amcl[:, 0] - r[0])))
        o = nearest(odom, r[0])
        rows_b.append((r[0] - t0, o[1], o[2], yaw_manual(*o[3:7]), r[1], r[2], amcl_yaw[k], d_pos[k], d_yaw[k]))
    with open(os.path.join(out_dir, "tabel_odom_amcl.csv"), "w") as f:
        wcsv = csv.writer(f)
        wcsv.writerow(["t_s", "x_odom", "y_odom", "yaw_odom", "x_amcl", "y_amcl", "yaw_amcl", "selisih_posisi_m", "selisih_yaw_rad"])
        for r in rows_b:
            wcsv.writerow(["%.2f" % r[0]] + ["%.3f" % v for v in r[1:]])
    print("\n[b] /odom vs /amcl_pose (selisih dihitung pada setiap pesan /amcl_pose)")
    for r in rows_b:
        print("  t=%6.1f  odom=(%+.3f, %+.3f, %+.3f)  amcl=(%+.3f, %+.3f, %+.3f)  dpos=%.3f m  dyaw=%+.3f rad" % r)
    print("  selisih posisi: rata-rata %.3f m, RMS %.3f m, maks %.3f m" % (d_pos.mean(), np.sqrt((d_pos ** 2).mean()), d_pos.max()))
    print("  selisih yaw   : rata-rata |.| %.3f rad (%.1f deg), maks %.3f rad (%.1f deg)" % (
        np.abs(d_yaw).mean(), math.degrees(np.abs(d_yaw).mean()), np.abs(d_yaw).max(), math.degrees(np.abs(d_yaw).max())))
    c_mag = np.hypot(corr[:, 1], corr[:, 2])
    print("  koreksi map->odom (AMCL): translasi rata-rata %.3f m, maks %.3f m; rotasi maks %.2f deg" % (
        c_mag.mean(), c_mag.max(), math.degrees(np.abs(corr[:, 3]).max())))

    dr = dead_reckoning(odom, cmd)
    dr_err = np.array([math.hypot(r[1] - nearest(odom, r[0])[1], r[2] - nearest(odom, r[0])[2]) for r in dr])
    print("  dead-reckoning /cmd_vel: galat akhir %.3f m, maks %.3f m, galat yaw akhir %.1f deg" % (
        dr_err[-1], dr_err.max(), math.degrees(wrap(dr[-1, 3] - odom_yaw[-1]))))

    # ---------------- plot lintasan di atas peta ----------------
    cfg = yaml.safe_load(open(os.path.join(pkg, "maps", "map.yaml")))
    img = np.array(Image.open(os.path.join(pkg, "maps", cfg["image"])))
    res, (ox, oy) = cfg["resolution"], cfg["origin"][:2]
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]
    known = np.argwhere(img != 205)
    (r0, c0), (r1, c1) = known.min(0), known.max(0)
    xlim = (ox + c0 * res - 0.5, ox + c1 * res + 0.5)
    ylim = (oy + (h - r1) * res - 0.5, oy + (h - r0) * res + 0.5)

    fig, ax = plt.subplots(figsize=(9, 6.5), dpi=150)
    ax.imshow(img, cmap="gray", extent=extent, vmin=0, vmax=255)
    ax.plot(dr[:, 1], dr[:, 2], "--", color="#d62728", lw=1.1, label="Dead-reckoning /cmd_vel (tanpa koreksi)")
    ax.plot(odom[:, 1], odom[:, 2], color="#1f77b4", lw=1.4, label="/odom")
    ax.plot(amcl[:, 1], amcl[:, 2], ".", color="#ff7f0e", ms=3, label="/amcl_pose")
    sel_o = np.arange(0, len(odom), 150)         # panah /odom setiap ~5 s
    ax.quiver(odom[sel_o, 1], odom[sel_o, 2], np.cos(odom_yaw[sel_o]), np.sin(odom_yaw[sel_o]),
              color="#1f77b4", scale=32, width=0.0035, zorder=3)
    sel_a = np.arange(0, len(amcl), 5)
    ax.quiver(amcl[sel_a, 1], amcl[sel_a, 2], np.cos(amcl_yaw[sel_a]), np.sin(amcl_yaw[sel_a]),
              color="#ff7f0e", scale=32, width=0.0035, zorder=4)
    sel_d = np.linspace(0, len(dr) - 1, 30).astype(int)
    ax.quiver(dr[sel_d, 1], dr[sel_d, 2], np.cos(dr[sel_d, 3]), np.sin(dr[sel_d, 3]),
              color="#d62728", scale=32, width=0.0035, zorder=2)
    k_max = int(np.argmax(d_pos))
    zx, zy = amcl[k_max, 1], amcl[k_max, 2]
    ax.add_patch(plt.Rectangle((zx - 1.2, zy - 1.2), 2.4, 2.4, fill=False, ec="#2ca02c", lw=1.2, ls="-"))
    ax.text(zx + 1.25, zy + 1.2, "Gambar zoom", color="#2ca02c", fontsize=7, va="top")
    ax.plot(odom[0, 1], odom[0, 2], "o", color="#2ca02c", ms=8, label="Titik awal")
    ax.plot(dr[-1, 1], dr[-1, 2], "x", color="#d62728", ms=9, mew=2, label="Akhir dead-reckoning")
    ax.set_xlim(min(xlim[0], dr[:, 1].min() - 0.5), max(xlim[1], dr[:, 1].max() + 0.5))
    ax.set_ylim(min(ylim[0], dr[:, 2].min() - 0.5), max(ylim[1], dr[:, 2].max() + 0.5))
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_aspect("equal")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "lintasan_pose.png"))
    plt.close(fig)

    # ---------------- zoom pada titik dengan selisih /odom - /amcl_pose terbesar ----------------
    fig, ax = plt.subplots(figsize=(6, 6), dpi=150)
    ax.imshow(img, cmap="gray", extent=extent, vmin=0, vmax=255)
    win_o = (np.abs(odom[:, 1] - zx) < 1.4) & (np.abs(odom[:, 2] - zy) < 1.4)
    ax.plot(odom[:, 1], odom[:, 2], color="#1f77b4", lw=1.6, label="/odom")
    ax.plot(amcl[:, 1], amcl[:, 2], "o-", color="#ff7f0e", ms=4, lw=0.8, label="/amcl_pose")
    sel = np.where(win_o)[0][::15]
    ax.quiver(odom[sel, 1], odom[sel, 2], np.cos(odom_yaw[sel]), np.sin(odom_yaw[sel]),
              color="#1f77b4", scale=14, width=0.006, zorder=3)
    ax.quiver(amcl[:, 1], amcl[:, 2], np.cos(amcl_yaw), np.sin(amcl_yaw),
              color="#ff7f0e", scale=14, width=0.006, zorder=4)
    for k, r in enumerate(amcl):                 # garis penghubung pasangan pose pada waktu yang sama
        o = nearest(odom, r[0])
        ax.plot([o[1], r[1]], [o[2], r[2]], color="#555555", lw=0.6, zorder=2)
    ax.set_xlim(zx - 1.2, zx + 1.2)
    ax.set_ylim(zy - 1.2, zy + 1.2)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_aspect("equal")
    ax.legend(loc="upper right", fontsize=8, framealpha=0.9)
    ax.set_title("Selisih maksimum %.3f m pada t = %.1f s" % (d_pos[k_max], amcl[k_max, 0] - t0), fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "lintasan_pose_zoom.png"))
    plt.close(fig)

    # ---------------- plot selisih terhadap waktu ----------------
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 5.5), dpi=150, sharex=True)
    a1.plot(amcl[:, 0] - t0, d_pos, ".-", color="#ff7f0e", ms=3, lw=0.8, label="|/amcl_pose - /odom|")
    a1.plot(corr[:, 0] - t0, c_mag, color="#9467bd", lw=1.0, label="Koreksi map->odom dari AMCL (translasi)")
    a1.plot(dr[:, 0] - t0, dr_err, "--", color="#d62728", lw=1.0, label="|dead-reckoning - /odom|")
    a1.set_ylabel("Selisih posisi (m)")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=8)
    a2.plot(amcl[:, 0] - t0, np.degrees(d_yaw), ".-", color="#ff7f0e", ms=3, lw=0.8, label="yaw /amcl_pose - yaw /odom")
    dr_dyaw = [math.degrees(wrap(r[3] - yaw_manual(*nearest(odom, r[0])[3:7]))) for r in dr]
    a2.plot(dr[:, 0] - t0, dr_dyaw, "--", color="#d62728", lw=1.0, label="yaw dead-reckoning - yaw /odom")
    a2.set_ylabel("Selisih yaw (derajat)")
    a2.set_xlabel("Waktu sejak awal rekaman (s)")
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "selisih_pose.png"))
    plt.close(fig)
    print("  selisih maksimum pada t=%.1f s, posisi amcl (%.2f, %.2f)" % (amcl[k_max, 0] - t0, zx, zy))
    print("\nTersimpan di %s: tabel_yaw.csv, tabel_odom_amcl.csv, lintasan_pose.png, lintasan_pose_zoom.png, selisih_pose.png" % out_dir)


if __name__ == "__main__":
    main()
