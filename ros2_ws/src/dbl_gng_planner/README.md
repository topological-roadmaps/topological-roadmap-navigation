# dbl_gng_planner: global planner DBL-GNG + A* untuk robot pemandu

Satu sumber kode untuk **robot nyata (Jetson)** dan **simulasi (laptop, folder `~/eksperimen_dbl_gng`)**. Hanya numpy. Berdiri sendiri: tidak
membutuhkan laptop, simulasi, atau internet saat robot berjalan.

## Cara kerja
- Peta statis (`/map`) -> roadmap **DBL-GNG** (batch learning, node awal tersebar, penambahan node berkelompok, pemotongan sisi lemah). Dibangun sekali per
  peta lalu disimpan di `~/.cache/dbl_gng_planner`. Jumlah node otomatis dari luas ruang bebas (jarak antar node ~0,32 m, 300-1500 node).
- **A\*** di graf; biaya sisi dari costmap global hidup. Jalur dihaluskan (pintas garis pandang) dan dipecah tiap 5 cm.
- **Adaptif:** sisi yang tertutup rintangan dinamis diputus seketika; node/sisi di zona orang (`/people`, elips memanjang ke arah gerak) diputus;
  hanya node di sekitar gangguan yang belajar ulang (DBL-GNG lokal, 0,1-0,3 detik di Jetson); begitu gangguan pergi, roadmap dasar kembali seketika.
- Aksi `nav2_msgs/ComputePathToPose` bernama `compute_path_to_pose_gng`; BT `guide_robot_nav/behavior_trees/navigate_gng.xml` merencanakan ulang 3 Hz.

## Robot nyata
`navigation_real.launch.py` (dipakai `robot-nav.service`) sekarang bawaan `global_planner:=gng`:
- membuat salinan parameter Nav2 di `/tmp/nav2_real_params_gng.yaml` (BT DBL-GNG, `default_server_timeout: 500`); `nav2_real_params.yaml` ASLI tidak diubah;
- menjalankan `gng_planner_node` (respawn otomatis bila mati) dengan `config/gng_planner_real.yaml`; `robot_radius` dibaca dari `nav2_real_params.yaml`;
- bila paket ini tidak terpasang, otomatis memakai planner bawaan Nav2.

Perintah:
| | |
|---|---|
| Pakai planner Nav2 bawaan | `ros2 launch guide_robot_nav navigation_real.launch.py global_planner:=nav2 ...` |
| Bangun roadmap lebih dulu | `ros2 run dbl_gng_planner bangun_roadmap <peta.yaml>` (`~/robot.sh nav <peta>` sudah melakukannya) |
| Lihat di RViz laptop | `rviznav`: biru = sisi aktif, oranye = putus costmap, merah = putus orang, jalur magenta = `/gng_plan` |

Beban Jetson (terukur): `gng_planner_node` idle ~2-5% CPU, ~75 MB; perencanaan A* ~10 ms (peta lab 1500 node); pembaruan graf lokal 80-300 ms hanya saat ada
rintangan/orang baru; marker RViz hanya disusun bila ada pelanggan. Pembangunan roadmap pertama untuk peta baru ~16 detik (peta_lab 1500 node).

## Batas yang perlu diketahui
- Kecepatan robot nyata dibatasi motor (~0,37 m/s, `arduino_bridge max_wheel_speed`), bukan planner.
- Goal di dalam rintangan/zona inscribed ditolak segera; pilih titik yang lapang (>= 0,5 m dari perabot).
- Orang di belakang robot tidak terdeteksi (lidar 240 derajat ke depan).

## Pengembangan
`python3 -m unittest discover -s test` (parameter otomatis + cache). Tes planner lengkap ada di `~/eksperimen_dbl_gng/ros2_ws/src/dbl_gng_exp/test`.
Metode: Siow dkk., "Distributed Batch Learning of Growing Neural Gas", Mathematics 12(12):1909 (2024); kode acuan CornerSiow/DBL-GNG (MIT).
