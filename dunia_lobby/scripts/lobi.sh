#!/usr/bin/env bash
# Buka dunia lobby + robot + orang:  scripts/lobi.sh [gui:=false] [orang:=8] [kamera:=true]
# Berjalan sebagai grup proses sendiri (setsid) dengan PID di /tmp/lobby_sim/lobi.pid, supaya bersihkan.sh hanya menghentikan ini.
source "$(dirname "$0")/env.sh"
# pengaman: dua simulasi lobby sekaligus berebut port Gazebo dan menggandakan penggerak orang (orang berkedip)
if pgrep -f 'lobby[.]launch[.]py' >/dev/null && [ -z "$LOBI_SETSID" ]; then
  echo "Simulasi lobby sudah berjalan. Jalankan dulu:  scripts/bersihkan.sh   (lalu scripts/lobi.sh lagi)"; exit 1
fi
mkdir -p /tmp/lobby_sim
if [ -z "$LOBI_SETSID" ]; then LOBI_SETSID=1 exec setsid "$0" "$@"; fi
echo $$ > /tmp/lobby_sim/lobi.pid
exec ros2 launch lobby_sim lobby.launch.py "$@"
