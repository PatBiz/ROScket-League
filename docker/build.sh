#!/usr/bin/env bash
# Construit l'image avec l'UID et le GID de l'utilisateur courant.
# On lit le groupe principal du compte, car sg ou newgrp changent le groupe courant.
set -euo pipefail

cd "$(dirname "$0")"
UTILISATEUR="$(id -un)"
docker build -t roscket-humble \
    --build-arg USER_UID="$(id -u "$UTILISATEUR")" \
    --build-arg USER_GID="$(id -g "$UTILISATEUR")" \
    .
