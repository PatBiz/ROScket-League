# ROScket League

## Membres

- Benady Semy
- Bizot Patrick
- Reynier Dorian

## Organisation du dépôt

| Dossier | Paquet | Rôle |
|---|---|---|
| `docker/` | | environnement ROS2 Humble commun au groupe |
| `Interfaces/` | `roscket_interfaces` | messages échangés entre nos nœuds |
| `ForceField/` | `roscket_force_field` | champ de forces d'Arkin, qui publie `/cmd_vel` |
| `BehaviorTree/` | `roscket_bt` | arbre de comportement, qui décide de la tâche |
| `SLAM/` | `roscket_slam` | carte de l'arène au LiDAR avec `slam_toolbox` |
| `Description/` | `roscket_description` | modèle du robot, avec sa caméra inclinable |
| `Simulation/` | `roscket_simulation` | arène du match, pylônes et balle de tennis pour Gazebo Fortress |
| `docs/` | | architecture du robot et contrat entre les nœuds |

Le travail en cours et sa répartition sont dans `TODO.md`.

## Démarrer

L'installation de Docker est décrite dans `docker/README.md`. Ensuite, depuis la racine :

```bash
docker/build.sh
```

```bash
docker/run.sh colcon build
```

Pour ouvrir l'arène du match sous Gazebo Fortress, avec la balle et le robot :

```bash
docker/run.sh ros2 launch roscket_simulation arena.launch.py
```

Pour cartographier l'arène avec le LiDAR, en laissant le robot errer :

```bash
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py rviz:=true
```

Pour faire errer le robot, encore sous Gazebo Classic :

```bash
docker/run.sh ros2 launch roscket_bt simulation.launch.py
```
