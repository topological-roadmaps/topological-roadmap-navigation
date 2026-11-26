#!/usr/bin/env bash
# Uji asap tiap planner di dunia lobby statis (0 orang): satu tujuan, laporan satu baris per planner.
#   scripts/uji_asap.sh [planner ...]      (bawaan: dbl_gng gng prm voronoi)     tujuan: depan meja resepsionis
D="$(cd "$(dirname "$0")/.." && pwd)"; source "$D/scripts/env.sh"
PL="${@:-dbl_gng gng prm voronoi}"; mkdir -p /tmp/lobby_sim
for p in $PL; do
  bash "$D/scripts/bersihkan.sh" >/dev/null 2>&1
  (setsid "$D/scripts/lobi.sh" gui:=false orang:=0 > /tmp/lobby_sim/asap_sim_$p.log 2>&1 &)
  for i in $(seq 1 60); do timeout 3 ros2 topic echo /clock --once >/dev/null 2>&1 && break; done; sleep 20
  (setsid "$D/scripts/nav.sh" "$p" mppi > /tmp/lobby_sim/asap_nav_$p.log 2>&1 &)
  case "$p" in dbl_gng|gng|prm|voronoi)    # planner graf: goal sebelum graf siap ditolak -> tunggu penanda "siap" di log
    for _ in $(seq 1 90); do grep -aqE "Roadmap siap|Graf .* siap" /tmp/lobby_sim/asap_nav_$p.log && break; sleep 2; done;; esac
  echo -n "$p: "; python3 -W ignore "$D/scripts/uji_goal.py" 3.5 4.3 1.5708 240 2>&1 | tail -1
done
bash "$D/scripts/bersihkan.sh" >/dev/null 2>&1; echo selesai
