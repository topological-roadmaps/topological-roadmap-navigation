#!/usr/bin/env bash
# Lanjutkan kampanye pengambilan ulang: jalankan hanya sesi yang belum lengkap (< 5 percobaan di trials.csv), dalam urutan acak yang sama (urutan_sesi.txt).
#   TEB_PARAMS=<teb_params_beku.yaml> scripts/ambil_ulang_lanjut.sh <tanggal>
D="$(cd "$(dirname "$0")/.." && pwd)"; source "$D/scripts/env.sh"
TGL=${1:?tanggal}; RAW=$HOME/skripsi_perbandingan_planner/data_baru_fix/data/raw; TEB=${TEB_PARAMS:?isi TEB_PARAMS}
OUT_M=$RAW/rute3_mppi_$TGL; OUT_T=$RAW/rute3_teb_$TGL
while read -r C P S; do
  [ -z "$C" ] && continue
  if [ "$C" = teb ]; then OUT=$OUT_T; export NAV_EXTRA="teb_params:=$TEB"; else OUT=$OUT_M; export NAV_EXTRA=""; fi
  n=$( [ -f "$OUT/trials.csv" ] && awk -F, -v p="$P" -v s="$S" 'NR>1 && $1==p && $2==s' "$OUT/trials.csv" | wc -l || echo 0)
  [ "$n" -ge 5 ] && { echo "lewati $C $P $S (sudah $n/5)"; continue; }
  echo "== sesi (lanjut) $C $P $S $(date +%H:%M)"
  CTRL=$C BEREAKSI=false FASE_AWAL_S=0.0 RESET_ORANG=1 bash "$D/scripts/sesi.sh" "$P" "$S" "$OUT" 5 3
done < "$OUT_M/urutan_sesi.txt"
echo "LANJUT-SELESAI $(date +%H:%M)"
