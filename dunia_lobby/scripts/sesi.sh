#!/usr/bin/env bash
# Satu sesi pengambilan data: bersihkan -> dunia -> Nav2 -> runner. Ulang otomatis (maks 3x) bila sesi mati di tengah jalan;
# percobaan yang sudah tercatat di trials.csv dilewati.
#   Pengambilan ulang (pejalan identik): BEREAKSI=false FASE_AWAL_S=0.0 RESET_ORANG=1 (bawaan: perilaku lama)
#   NAV_EXTRA="teb_params:=/jalur/berkas.yaml" meneruskan argumen tambahan ke nav_lobby.launch.py
#   [CTRL=teb] scripts/sesi.sh <planner> <statis|dinamis> <folder_keluaran> [jumlah_ulangan] [rute...]   (CTRL bawaan: mppi)
D="$(cd "$(dirname "$0")/.." && pwd)"; source "$D/scripts/env.sh"
P=$1; S=$2; OUT=$3; U=${4:-5}; shift 4 2>/dev/null; RUTE=${@:-1 2 3}
mkdir -p /tmp/lobby_sim "$OUT"; ORANG=0; [ "$S" = dinamis ] && ORANG=8
TARGET=$(( U * $(echo $RUTE | wc -w) ))
for coba in 1 2 3; do
  bash "$D/scripts/bersihkan.sh" >/dev/null 2>&1
  (setsid "$D/scripts/lobi.sh" gui:=false orang:=$ORANG bereaksi:=${BEREAKSI:-true} fase_awal_s:=${FASE_AWAL_S:-0.0} > "$OUT/sim_${P}_${S}.log" 2>&1 &)
  for i in $(seq 1 60); do timeout 3 ros2 topic echo /clock --once >/dev/null 2>&1 && break; done; sleep 20
  (setsid "$D/scripts/nav.sh" "$P" "${CTRL:-mppi}" seed:=1 stats_csv:="$OUT/plan_${P}_${S}.csv" $NAV_EXTRA > "$OUT/nav_${P}_${S}.log" 2>&1 &)
  case "$P" in dbl_gng|gng|prm|voronoi)
    for _ in $(seq 1 90); do grep -aqE "Roadmap siap|Graf .* siap" "$OUT/nav_${P}_${S}.log" && break; sleep 2; done;; esac
  python3 -W ignore "$D/scripts/run_trials.py" --planner "$P" --skenario "$S" --out "$OUT" --ulangan "$U" --rute $RUTE ${RESET_ORANG:+--reset_orang} 2>&1 | grep -v "Warning\|numpy\|Axes3D"
  n=$( [ -f "$OUT/trials.csv" ] && awk -F, -v p="$P" -v s="$S" 'NR>1 && $1==p && $2==s' "$OUT/trials.csv" | wc -l || echo 0)
  [ "$n" -ge "$TARGET" ] && break
  echo "sesi $P/$S belum lengkap ($n/$TARGET), percobaan ulang $coba"
done
bash "$D/scripts/bersihkan.sh" >/dev/null 2>&1; echo "sesi $P $S selesai: $n/$TARGET percobaan"
