#!/usr/bin/env bash
# Lance un conteneur ROS2 Humble avec l'affichage, la carte graphique et le réseau de l'hôte.
# Sans argument, ouvre un shell. Sinon, lance la commande donnée.
set -euo pipefail

# La racine du dépôt sert de workspace : colcon y cherche les paquets et y range ses
# dossiers build, install et log.
DEPOT="$(cd "$(dirname "$0")/.." && pwd)"
DOMAINE="${ROS_DOMAIN_ID:-0}"

# Sous Wayland, les fenêtres passent par XWayland : on autorise les clients locaux.
if ! xhost +local: > /dev/null 2>&1; then
    echo "Affichage indisponible : RViz et Gazebo ne pourront pas ouvrir de fenêtre." >&2
fi

# Le GID des groupes video et render change d'une machine à l'autre.
GPU_ARGS=()
for f in /dev/dri/*; do
    if [ -c "$f" ]; then
        GPU_ARGS+=(--device "$f" --group-add "$(stat -c %g "$f")")
    fi
done

TTY_ARGS=(-i)
if [ -t 0 ]; then
    TTY_ARGS=(-it)
fi

# --net=host laisse passer le multicast de la découverte DDS vers le Wi-Fi.
# --ipc=host évite que Fast DDS tente une mémoire partagée qu'il ne peut pas joindre.
# --init transmet les signaux, sans quoi le PID 1 du conteneur ignore Ctrl-C et SIGTERM.
# TINI_KILL_PROCESS_GROUP les envoie à tout le groupe : ros2 run lance le nœud comme
# sous-processus et attend qu'il reçoive lui-même le signal.
exec docker run "${TTY_ARGS[@]}" --rm --init \
    -e TINI_KILL_PROCESS_GROUP=1 \
    --net=host --ipc=host \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    "${GPU_ARGS[@]}" \
    -e ROS_DOMAIN_ID="$DOMAINE" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" \
    -v "$DEPOT":/ws \
    roscket-humble "$@"
