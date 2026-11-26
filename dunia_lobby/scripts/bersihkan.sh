#!/usr/bin/env bash
# Hentikan SEMUA simulasi lobby (peluncur lobby.launch.py dan gzserver dengan dunia /tmp/lobby_sim). Tidak menyentuh Gazebo lain.
grupkan() { for p in $(pgrep -f "$1"); do ps -o pgid= -p "$p"; done | sort -u; }
G=$(grupkan 'lobby[.]launch[.]py')
for g in $G; do kill -INT -- -"$g" 2>/dev/null; done
for _ in $(seq 1 20); do pgrep -f 'lobby[.]launch[.]py' >/dev/null || break; sleep 1; done
for g in $G; do kill -KILL -- -"$g" 2>/dev/null; done
for p in $(pgrep -f 'gzserver /tmp/lobby_sim/'); do kill -KILL "$p" 2>/dev/null; done
rm -f /tmp/lobby_sim/lobi.pid; sleep 1; echo bersih
