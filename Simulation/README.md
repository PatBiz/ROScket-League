# Simulation : l'arène sous Gazebo Fortress

Le paquet ROS2 `roscket_simulation` lance le terrain de match dans Gazebo Fortress, avec
une balle de tennis et notre robot, décrit dans `Description/`. Le monde n'a besoin de
rien télécharger : il tourne hors ligne.

## Lancer

```bash
docker/run.sh ros2 launch roscket_simulation arena.launch.py
```

| Argument | Défaut | Rôle |
|---|---|---|
| `gui` | `true` | ouvre la fenêtre de Gazebo |
| `rviz` | `false` | ouvre RViz2 avec le robot, le LiDAR, l'image, la balle et le champ de forces |
| `x`, `y`, `yaw` | `-0.5`, `0.0`, `0.0` | position de départ du robot |
| `odom_in_arena` | `true` | place `odom` dans `arena` ; passer `false` quand le SLAM publie `map -> odom` |
| `arena_config` | `config/arena.yaml` | dimensions du terrain et position des pylônes |
| `camera_pitch` et les autres | voir `Description/README.md` | réglage de la caméra |

Sur un ThinkPad T480, sans fenêtre, la simulation tient le temps réel. La vitesse avec la
fenêtre de Gazebo n'est pas encore mesurée.

## Le terrain

Les dimensions sont dans `config/arena.yaml`, et `models/arena/arena.sdf.xacro` en
construit le modèle au lancement. Les valeurs par défaut suivent les règles proposées le
24/11/2026, en attendant les cotes du vrai terrain :

- un terrain de 2 m sur 1,5 m, centré sur l'origine du monde, avec des bords de 25 cm ;
- un but de 50 cm de large et 25 cm de fond au milieu de chaque petit côté, bleu en x
  négatif et rouge en x positif, avec deux poteaux de 25 cm ;
- quatre pylônes orange de 30 cm, en (±0,5 ; ±0,45). Le LiDAR, à 18,2 cm du sol, voit
  les pylônes et les bords, mais pas la balle.

Pour un autre terrain, on copie le fichier et on passe son chemin à `arena_config`.

## La balle

La balle fait 6,7 cm et 57 g. Gazebo publie sa vraie position à 50 Hz sur
`/sim/ball/pose`, dans le repère `arena`. Ce topic n'existe qu'en simulation : il sert à
mesurer l'erreur du suivi, jamais à le nourrir.

`roll_ball` pose la balle au repos, puis la lance :

```bash
docker/run.sh ros2 run roscket_simulation roll_ball --x 0.0 --y -0.5 --speed 1.0 --heading 90
```

`--heading` donne la direction en degrés, 0 vers le but rouge et 90 vers y positif. Sans
`--speed`, la balle est seulement posée, ce qui sert à régler la caméra. Fortress ne sait
pas fixer la vitesse d'un corps libre : le script recrée donc la balle pour l'arrêter, puis
lui donne une force et un couple pendant un pas de 1 ms, pour qu'elle parte en roulant sans
glisser. Mesuré : une consigne de 1 m/s donne 1,000 m/s.

Deux limites du moteur physique, à garder en tête pour le suivi :

- La balle ne ralentit pas : DART n'a pas de résistance au roulement.
- Elle ne rebondit pas sur les bords : elle s'y arrête.

## Les repères

La position de la balle est dans `arena`, alors que l'odométrie part de `odom`, là où le
robot apparaît. Le lancement publie un lien fixe de `arena` vers `odom` à la position de
départ. Ce lien est juste au départ, puis dérive avec l'odométrie des roues.

Quand le SLAM tourne, il publie lui-même `map -> odom`. Un repère ne pouvant avoir qu'un
seul parent, on coupe alors le lien fixe avec `odom_in_arena:=false` :
`arena_slam.launch.py` de `SLAM/` s'en charge.

## Les topics

En plus de ceux du robot, `/scan`, `/odom`, `/tf`, `/imu`, `/joint_states` et `/cmd_vel` :

| Topic | Type | Rôle |
|---|---|---|
| `/rgb_camera/image` | `sensor_msgs/Image` | image couleur, 640 × 480 à 15 Hz |
| `/rgb_camera/camera_info` | `sensor_msgs/CameraInfo` | calibration, dans `camera_color_optical_frame` |
| `/depth_camera/image`, `/depth_camera/points` | | seulement avec `depth_camera:=true` |
| `/sim/ball/pose` | `geometry_msgs/PoseStamped` | vraie position de la balle |
| `/world/arena/wrench` | `ros_gz_interfaces/EntityWrench` | force sur un pas, utilisée par `roll_ball` |
