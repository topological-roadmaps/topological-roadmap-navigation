#!/usr/bin/env bash
# Gabungkan video Gazebo (serong, kiri) dan RViz (kanan) per planner menjadi SATU video: hasil/.../rekaman/<planner>.mp4
# Durasi RViz (waktu nyata) diselaraskan dengan Gazebo (waktu simulasi) lewat setpts. Komponen dipindah ke rekaman/komponen/.
R=${1:-$HOME/skripsi_perbandingan_planner/hasil/rute3_20261106/rekaman}
declare -A N=([dbl_gng]="DBL-GNG" [gng]="GNG" [prm]="PRM" [voronoi]="Voronoi")
mkdir -p "$R/komponen"
for P in dbl_gng gng prm voronoi; do
  G="$R/gazebo/${P}_dinamis_serong.mp4"; V="$R/rviz/${P}_rviz.mp4"
  [ -f "$G" ] && [ -f "$V" ] || { echo "lewati $P: berkas belum ada"; continue; }
  dg=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$G"); dr=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$V")
  printf '%s' "${N[$P]} + A* + ${LOKAL:-MPPI}  |  dynamic environment (8 people)  |  left - Gazebo, right - RViz" > /tmp/lobby_sim/cap_$P.txt
  ffmpeg -y -loglevel error -i "$G" -i "$V" -filter_complex \
   "[0:v]scale=-2:540,setsar=1[a];[1:v]setpts=PTS*${dg}/${dr},scale=-2:540,setsar=1[b];[a][b]hstack=inputs=2,drawtext=textfile=/tmp/lobby_sim/cap_$P.txt:x=20:y=12:fontsize=22:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=6[v]" \
   -map "[v]" -r 10 -c:v libx264 -pix_fmt yuv420p -crf 21 "$R/${P}.mp4" && echo "ok $P (gazebo ${dg}s, rviz ${dr}s -> disamakan)"
done
