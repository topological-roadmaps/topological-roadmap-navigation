#!/usr/bin/env bash
# Rekam semua kombinasi (4 planner x statis/dinamis) untuk SATU pengendali pada pengaturan baru; menyimpan yang TERBAIK ke data_baru_fix/hasil/<folder>/rekaman/.
#   CTRL=mppi|teb [TEB_PARAMS=...yaml] scripts/rekam_semua_baru.sh [tanggal]
D="$(cd "$(dirname "$0")/.." && pwd)"; TGL=${1:-$(date +%Y%m%d)}; C=${CTRL:-mppi}
BASE=$HOME/skripsi_perbandingan_planner/data_baru_fix
export HASIL=$BASE/hasil/rute3_${C}_$TGL/rekaman; OUT=$BASE/data/raw/rekaman_mentah_${C}_$TGL; mkdir -p "$HASIL" "$OUT"
[ "$C" = teb ] && export NAV_EXTRA="teb_params:=${TEB_PARAMS:?isi TEB_PARAMS}" || export NAV_EXTRA=""
export CTRL=$C
for S in dinamis statis; do for P in dbl_gng gng prm voronoi; do
  echo "== rekam $C $P $S $(date +%H:%M)"; bash "$D/scripts/rekam_sesi_baru.sh" "$P" "$S" "$OUT"
done; done
echo "REKAM-SEMUA-SELESAI $C $(date +%H:%M)"
