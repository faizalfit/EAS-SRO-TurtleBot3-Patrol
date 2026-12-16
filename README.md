# eas_5022241019: Robot Patroli Otonom TurtleBot3

Evaluasi Akhir Semester **Sistem Robot Otonom** (EE234755), Gasal 2026/2027, Departemen Teknik Elektro ITS.

| | |
|---|---|
| Nama | Faizal Fitrohni |
| NRP | 5022241019 |
| Video demo | https://youtu.be/i9iQFhawnJI |
| Berkas rosbag | [Google Drive](https://drive.google.com/drive/folders/1G8I7hLvuIddZR7jPxh_s3jkz_1irCa_k?usp=sharing) (`mapping.bag`, `mission.bag`; salinan juga ada di folder `bags/`) |

TurtleBot3 Burger (simulasi Gazebo, ROS 1 Noetic) berpatroli di dunia `turtlebot3_house`:
robot memakai peta hasil gmapping, melokalisasi diri dengan AMCL, mengunjungi titik patroli
di beberapa ruangan secara berurutan lewat `move_base`, lalu kembali ke titik awal tanpa teleop.

## Lingkungan

- Ubuntu 20.04 (WSL2), ROS 1 Noetic, Gazebo 11
- `export TURTLEBOT3_MODEL=burger`
- Paket bawaan: `turtlebot3`, `turtlebot3_simulations`, `slam_gmapping`, `amcl`, `move_base`,
  `dwa_local_planner`, `map_server`

## Instalasi

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-slam-gmapping ros-noetic-navigation ros-noetic-dwa-local-planner

cd ~/catkin_ws/src
# folder hasil clone harus bernama eas_5022241019 (sama dengan nama package)
git clone https://github.com/faizalfit/EAS-SRO-TurtleBot3-Patrol.git eas_5022241019
cd ~/catkin_ws && catkin_make
source devel/setup.bash
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
```

## Menjalankan misi patroli (Soal 2 & 4)

```bash
# Terminal 1: simulasi
roslaunch turtlebot3_gazebo turtlebot3_house.launch

# Terminal 2: map_server + AMCL + move_base + seluruh node misi + RViz (misi mulai otomatis)
roslaunch eas_5022241019 eas_patrol.launch
```

Argumen penting `eas_patrol.launch`:

| Argumen | Default | Keterangan |
|---|---|---|
| `patrol_file` | `config/patrol_points.yaml` | berkas titik patroli |
| `auto_start` | `true` | `false` = tunggu panggilan `/start_patrol` |
| `return_home` | `true` | kembali ke titik awal setelah titik terakhir |
| `initial_pose_x/y/a` | `-3.0 / 1.0 / 0.0` | pose awal AMCL (posisi spawn) |
| `open_rviz` | `true` | buka RViz |

Mulai misi manual dengan titik sendiri (tanpa mengubah kode):

```bash
roslaunch eas_5022241019 eas_patrol.launch auto_start:=false
rosservice call /start_patrol "{points: [{x: -6.3, y: 3.0, theta: 1.57}, {x: 1.0, y: 3.5, theta: 1.57}], return_home: true}"
```

Merekam misi:

```bash
rosbag record -O bags/mission.bag /odom /amcl_pose /scan /cmd_vel /tf /tf_static
```

Hasil metrik per titik tersimpan di `results/patrol_metrics_<waktu>.csv`.

## Pemetaan (Soal 3)

```bash
roslaunch eas_5022241019 mapping.launch record:=false   # Gazebo + gmapping + RViz
rosrun turtlebot3_teleop turtlebot3_teleop_key
rosbag record -O bags/mapping.bag /scan /odom /tf /tf_static
rosrun eas_5022241019 save_map.py                       # -> maps/map.pgm, maps/map.yaml
rosrun eas_5022241019 plot_mapping_route.py <folder>    # plot lintasan pemetaan
```

## Analisis pose (Soal 5)

Membaca `bags/mission.bag`, membandingkan yaw manual (quaternion → atan2) dengan
`tf.transformations.euler_from_quaternion`, membandingkan `/odom` dengan `/amcl_pose`, dan
menambahkan lintasan dead-reckoning dari `/cmd_vel` untuk memperlihatkan drift odometri
(pada Gazebo, `/odom` memakai `odometrySource=world` sehingga tidak memiliki drift).

```bash
rosrun eas_5022241019 pose_analysis.py [folder_keluaran] [path_bag]   # default: results/, bags/mission.bag
# -> tabel_yaw.csv, tabel_odom_amcl.csv, lintasan_pose.png, lintasan_pose_zoom.png, selisih_pose.png
```

## Node buatan sendiri

| Node | Subscribe | Publish | Service / Action |
|---|---|---|---|
| `mission_manager` | `/obstacle_status`, TF `map→base_footprint` | `/patrol_status` | action client `move_base`, service `/start_patrol` |
| `safety_monitor` | `/scan` | `/obstacle_status` | - |
| `metrics_logger` | `/amcl_pose`, `/patrol_status`, `/obstacle_status` | `/robot_path`, `/patrol_markers` | - |

Custom message: `ObstacleStatus.msg`, `PatrolStatus.msg`. Custom service: `StartPatrol.srv`.

## Struktur

```
config/   patrol_points.yaml, rooms.yaml
launch/   eas_patrol.launch, mapping.launch
maps/     map.pgm, map.yaml
msg/      ObstacleStatus.msg, PatrolStatus.msg
srv/      StartPatrol.srv
rviz/     eas_patrol.rviz
scripts/  mission_manager.py, safety_monitor.py, metrics_logger.py, save_map.py, plot_mapping_route.py, pose_analysis.py
results/  CSV metrik misi, hasil analisis pose
bags/     mapping.bag (Soal 3), mission.bag (Soal 4 dan 5)
```
