# Environnement ROS2 Humble commun au groupe, pour les PC où Humble n'a pas de paquets.
FROM osrf/ros:humble-desktop-full

# TurtleBot3, sa simulation sous Gazebo Classic, le driver de la caméra OAK, le pont vers
# Foxglove et Cyclone DDS, le middleware imposé par le cours. BehaviorTree.CPP v4 sert à
# l'arbre de comportement, car la v3 tirée par Nav2 ne parle pas à Groot2.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-behaviortree-cpp \
        ros-humble-foxglove-bridge \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-slam-toolbox \
        ros-humble-turtlebot3 \
        ros-humble-turtlebot3-msgs \
        ros-humble-turtlebot3-simulations \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-depthai-ros \
        python3-colcon-common-extensions \
        sudo \
    && rm -rf /var/lib/apt/lists/*

# Déclarés après apt, sinon changer d'UID relancerait toute l'installation des paquets.
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

# Même UID et GID que sur l'hôte, pour que les fichiers créés dans le workspace monté
# restent à nous et non à root.
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}

ENV TURTLEBOT3_MODEL=burger
COPY env.sh /etc/roscket-env.sh
COPY --chmod=755 entrypoint.sh /entrypoint.sh
RUN echo 'source /etc/roscket-env.sh' >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
# Le cache de rosdep est propre à chaque utilisateur, et un conteneur jetable le perdrait.
RUN rosdep update --rosdistro humble
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
