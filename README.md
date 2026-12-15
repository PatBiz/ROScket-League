# ROScket League

## Membres

- Benady Semy
- Bizot Patrick
- Reynier Dorian
- Nasri Malak

## Organisation du dépôt

La racine du dépôt est le workspace ROS2. colcon y trouve seul chaque paquet.

| Dossier | Paquet | Rôle |
|---|---|---|
| `docker/` | | environnement ROS2 Humble commun au groupe |
| `Interfaces/` | `roscket_interfaces` | messages échangés entre nos nœuds |
| `ForceField/` | `roscket_force_field` | champ de forces d'Arkin, qui publie `/cmd_vel` |
| `BehaviorTree/` | `roscket_bt` | arbre de comportement, qui décide de la tâche |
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

Pour faire errer le robot, encore sous Gazebo Classic :

```bash
docker/run.sh ros2 launch roscket_bt simulation.launch.py
```
