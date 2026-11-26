#!/usr/bin/env bash
# Rekam semua kombinasi (4 planner x statis/dinamis); tiap sesi merekam 3 percobaan rute 3 dan menyimpan yang TERBAIK ke hasil/.../rekaman/.
D="$(cd "$(dirname "$0")/.." && pwd)"
export HASIL=$HOME/skripsi_perbandingan_planner/hasil/rute3_20261106/rekaman
OUT=$HOME/skripsi_perbandingan_planner/data/raw/rekaman_mentah; mkdir -p "$HASIL" "$OUT"
for S in dinamis statis; do for P in dbl_gng gng prm voronoi; do
  echo "== rekam $P $S $(date +%H:%M)"; bash "$D/scripts/rekam_sesi.sh" "$P" "$S" "$OUT"
done; done
echo "REKAM-SEMUA-SELESAI $(date +%H:%M)"
