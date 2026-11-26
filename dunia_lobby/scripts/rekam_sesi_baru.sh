#!/usr/bin/env bash
# VERSI BARU (pengambilan ulang 23 Nov 2026): pejalan identik/tidak bereaksi + reset tiap percobaan; NAV_EXTRA=teb_params:=... untuk TEB.
#   Rekaman adalah 3 percobaan TERPISAH dari data evaluasi (bukan bagian tabel); yang dipilih = terbaik dari 3 (kriteria di pilih_terbaik.py).
# Rekam 3 percobaan rute 3 untuk satu planner dan skenario (video + tangkapan layar Gazebo dan RViz), lalu pilih yang TERBAIK.
#   scripts/rekam_sesi.sh <planner> <statis|dinamis> <folder_keluaran>
# RViz berjalan di layar virtual Xephyr :9 (jendela kecil muncul di desktop; tidak menangkap layar Anda). Kamera virtual 10 Hz.
D="$(cd "$(dirname "$0")/.." && pwd)"; source "$D/scripts/env.sh"
P=$1; S=$2; OUT=$3; mkdir -p "$OUT" /tmp/lobby_sim; N=0; [ "$S" = dinamis ] && N=8
bash "$D/scripts/bersihkan.sh" >/dev/null 2>&1
pkill -x Xephyr 2>/dev/null; (Xephyr :9 -screen 1280x768 -ac -br -noreset > /tmp/lobby_sim/xephyr.log 2>&1 &); sleep 2
(setsid "$D/scripts/lobi.sh" gui:=false orang:=$N kamera:=rekam bereaksi:=false fase_awal_s:=0.0 > "$OUT/sim_${P}_${S}.log" 2>&1 &)
for i in $(seq 1 60); do timeout 3 ros2 topic echo /clock --once >/dev/null 2>&1 && break; done; sleep 20
(setsid "$D/scripts/nav.sh" "$P" "${CTRL:-mppi}" seed:=1 $NAV_EXTRA > "$OUT/nav_${P}_${S}.log" 2>&1 &)
case "$P" in dbl_gng|gng|prm|voronoi) for _ in $(seq 1 90); do grep -aqE "Roadmap siap|Graf .* siap" "$OUT/nav_${P}_${S}.log" && break; sleep 2; done;; esac
python3 "$D/scripts/buat_rviz_rekam.py" "$P" /tmp/lobby_sim/rekam_$P.rviz
(DISPLAY=:9 LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb QT_ACCESSIBILITY=0 setsid rviz2 -d /tmp/lobby_sim/rekam_$P.rviz > "$OUT/rviz_${P}_${S}.log" 2>&1 &)
sleep 12
(python3 -W ignore "$D/scripts/perekam.py" "$OUT" "${P}_${S}" > "$OUT/perekam_${P}_${S}.log" 2>&1 &)
sleep 3
TRIAL="$OUT/trial_${P}_${S}_$(date +%H%M%S)"
python3 -W ignore "$D/scripts/run_trials.py" --planner "$P" --skenario "$S" --out "$TRIAL" --rute 3 --ulangan 3 --rekam --reset_orang 2>&1 | grep -v "Warning\|numpy\|Axes3D"
for _ in $(seq 1 60); do grep -q "segmen 3 selesai" "$OUT/perekam_${P}_${S}.log" && break; sleep 3; done
python3 "$D/scripts/pilih_terbaik.py" "$TRIAL" "$OUT" "${P}_${S}" "${HASIL:-$OUT/terbaik}" "$S"
pkill -f "[p]erekam.py" ; pkill -x rviz2; pkill -x Xephyr
bash "$D/scripts/bersihkan.sh" >/dev/null 2>&1; echo "rekam $P $S selesai"
