#!/usr/bin/env bash
# Pengambilan ULANG data simulasi (inti): rute 3, 4 planner x {statis, dinamis} x 5 ulangan, pengendali MPPI dan TEB dalam SATU kampanye,
# urutan sesi diacak (seed 20261123, dicatat di meta.json). Pejalan identik dan tidak bereaksi, di-reset tiap percobaan dinamis. Tidak ada parameter
# yang diubah di antara sesi. Sesi yang mati karena masalah teknis diulang otomatis oleh sesi.sh (mekanisme lama).
#   TEB_PARAMS=<teb_params_beku.yaml> scripts/ambil_ulang.sh [tanggal YYYYMMDD]
# Keluaran: ~/skripsi_perbandingan_planner/data_baru_fix/data/raw/{rute3_mppi_<tgl>,rute3_teb_<tgl>}
D="$(cd "$(dirname "$0")/.." && pwd)"; source "$D/scripts/env.sh"
TGL=${1:-$(date +%Y%m%d)}; BASE=$HOME/skripsi_perbandingan_planner/data_baru_fix; RAW=$BASE/data/raw
TEB=${TEB_PARAMS:?isi TEB_PARAMS=<teb_params_beku.yaml>}; [ -f "$TEB" ] || { echo "TEB_PARAMS tidak ada: $TEB"; exit 1; }
OUT_M=$RAW/rute3_mppi_$TGL; OUT_T=$RAW/rute3_teb_$TGL; mkdir -p "$OUT_M" "$OUT_T"
python3 - "$OUT_M/urutan_sesi.txt" <<'PY'
import random, sys
s = [(c, p, k) for c in ('mppi', 'teb') for p in ('dbl_gng', 'gng', 'prm', 'voronoi') for k in ('statis', 'dinamis')]
random.Random(20261123).shuffle(s)
open(sys.argv[1], 'w').write('\n'.join(' '.join(x) for x in s) + '\n')
PY
cp "$OUT_M/urutan_sesi.txt" "$OUT_T/urutan_sesi.txt"
python3 "$D/scripts/buat_meta.py" mulai "$OUT_M" --pengendali mppi --tanggal "$TGL" --urutan "$OUT_M/urutan_sesi.txt" --fase_awal 0.0
python3 "$D/scripts/buat_meta.py" mulai "$OUT_T" --pengendali teb  --tanggal "$TGL" --urutan "$OUT_T/urutan_sesi.txt" --teb_params "$TEB" --fase_awal 0.0
cp "$TEB" "$OUT_T/teb_params_beku.yaml"
while read -r C P S; do
  [ -z "$C" ] && continue
  if [ "$C" = teb ]; then OUT=$OUT_T; export NAV_EXTRA="teb_params:=$TEB"; else OUT=$OUT_M; export NAV_EXTRA=""; fi
  echo "== sesi $C $P $S $(date +%H:%M)"
  CTRL=$C BEREAKSI=false FASE_AWAL_S=0.0 RESET_ORANG=1 bash "$D/scripts/sesi.sh" "$P" "$S" "$OUT" 5 3
done < "$OUT_M/urutan_sesi.txt"
python3 "$D/scripts/buat_meta.py" selesai "$OUT_M"; python3 "$D/scripts/buat_meta.py" selesai "$OUT_T"
echo "AMBIL-ULANG-SELESAI $(date +%H:%M)"
