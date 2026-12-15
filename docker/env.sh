# Environnement commun à toutes les commandes du conteneur : ROS2, Gazebo et notre workspace.
source /opt/ros/humble/setup.bash

# Cyclone DDS, comme dans le cours. Le robot doit utiliser le même middleware.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# Sans ce script, Gazebo ne trouve ni ses shaders ni ses modèles de base, comme le sol.
source /usr/share/gazebo/setup.sh

# Gazebo télécharge en ligne les modèles qu'il ne trouve pas sur place, ce qui bloque son
# démarrage. Tous nos modèles sont locaux, et la démo ne doit pas dépendre d'Internet.
export GAZEBO_MODEL_DATABASE_URI=""

if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
