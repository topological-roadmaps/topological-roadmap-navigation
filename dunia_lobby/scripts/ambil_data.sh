#!/usr/bin/env bash
# Pengambilan data penuh Gazebo: 4 planner x 2 skenario (statis, dinamis 8 orang) x 3 rute x 5 ulangan, semua dengan MPPI (bawaan) atau CTRL=teb.
#   scripts/ambil_data.sh [folder_keluaran] [ulangan]
# Hasil: <folder>/trials.csv, lintasan/*.csv, meta.json, log tiap sesi. Dapat dilanjutkan: jalankan lagi dengan folder yang sama
# (percobaan yang sudah tercatat dilewati).
D="$(cd "$(dirname "$0")/.." && pwd)"; source "$D/scripts/env.sh"
OUT=${1:-$HOME/skripsi_perbandingan_planner/data/raw/gazebo_$(date +%Y%m%d_%H%M)_utama}; U=${2:-5}; RUTE_AMBIL=${RUTE_AMBIL:-1 2 3}
mkdir -p "$OUT" /tmp/lobby_sim
python3 - "$OUT" "$U" <<'PY'
import hashlib, json, platform, sys, datetime, os
from pathlib import Path
out, u = sys.argv[1], int(sys.argv[2])
D = Path(os.environ['HOME']) / 'skripsi_perbandingan_planner' / 'dunia_lobby'
sha = lambda p: hashlib.sha1(Path(p).read_bytes()).hexdigest()[:12]
meta = dict(tanggal=datetime.datetime.now().isoformat(timespec='seconds'), host=platform.node(), python=platform.python_version(),
    planner=['dbl_gng', 'gng', 'prm', 'voronoi'], lokal=os.environ.get('CTRL', 'mppi'), skenario={'statis': 0, 'dinamis': 8}, rute={1: 'resepsionis', 2: 'ruangB_pintu_sempit (pintu 1,0 m)', 3: 'ruangA_ke_lorong_buntu'},
    ulangan=u, lokalisasi='kebenaran Gazebo (map->odom identitas)', parameter_graf={
        'dbl_gng': dict(max_nodes=1200, sample_step=0.12, epochs=60), 'gng': dict(max_nodes='otomatis', sinyal_per_node=110),
        'prm': dict(node_density=6.0, k_neighbors=10, max_edge=1.5), 'voronoi': dict(node_step=0.25, sep_min=0.30, spur_len=0.5, corner_ratio=0.5)},
    seed_graf=1, penghalusan='shortcut', replanning_hz=3, batas_waktu_percobaan_s=300,
    peta_sha1=sha(D / 'maps' / 'lobby.pgm'), dunia_sha1=sha(D / 'worlds' / 'lobby.world'),
    params_nav2_sha1=sha(D / 'ros2_ws/src/lobby_sim/config/nav2_params_lobby.yaml'),
    catatan='metrik dari kebenaran Gazebo; clearance = jarak badan robot (pusat - 0,27 m) ke rintangan statis peta; jarak_orang = pusat robot ke pusat orang')
Path(out, 'meta.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False))
PY
for S in dinamis statis; do for P in dbl_gng gng prm voronoi; do
  echo "== sesi $P $S $(date +%H:%M)"; bash "$D/scripts/sesi.sh" "$P" "$S" "$OUT" "$U" $RUTE_AMBIL
done; done
echo "AMBIL-DATA-SELESAI $(date +%H:%M)"
