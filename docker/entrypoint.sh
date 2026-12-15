#!/bin/bash
# Prépare l'environnement, puis lance la commande demandée.
source /etc/roscket-env.sh
exec "$@"
