# SLAM : la carte de l'arène au LiDAR

Le paquet ROS2 `roscket_slam` construit la carte de l'arène avec le LiDAR du TurtleBot3.
Il ne réimplémente pas le SLAM : il configure et lance `slam_toolbox`, le nœud standard de
ROS2 Humble, déjà présent dans l'image Docker. `slam_toolbox` fait le recalage des balayages
et l'optimisation de graphe ; notre paquet apporte les paramètres du LDS-01, le lancement,
la vue RViz et le branchement sur la simulation.

Le SLAM est hors de la boucle de contrôle : le champ de forces et l'arbre de comportement
continuent de lire `/scan` et `/odom` comme avant. La carte servira à AMCL pour localiser le
robot sur le terrain, puis à l'arbitre pour situer la balle et l'adversaire.

## Les entrées et les sorties

| Topic ou TF | Sens | Contenu |
|---|---|---|
| `/scan` | entrée | balayage du LDS-01, 360 points à 5 Hz, de 0,12 à 3,5 m |
| `/odom` et `odom -> base_footprint` | entrée | odométrie des roues et repère du robot |
| `/map` | sortie | `nav_msgs/OccupancyGrid`, publiée toutes les secondes |
| `map -> odom` | sortie | correction de la dérive de l'odométrie |
| `/slam/scan_colored` | sortie | `sensor_msgs/PointCloud2`, les points du LiDAR colorés pour RViz |
| `/slam_toolbox/graph_visualization` | sortie | graphe de poses pour le plugin RViz |

`/map` est publiée en *transient local* : RViz peut s'ouvrir après le début de la
cartographie et recevoir la carte courante.

## Lancer dans l'arène

```bash
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py
```

Ce lancement réunit l'arène de `Simulation/`, le SLAM et l'errance de `BehaviorTree/` :
le robot se déplace seul, et la carte se construit dans RViz2. Pour voir la carte :

```bash
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py rviz:=true
```

| Argument | Défaut | Rôle |
|---|---|---|
| `gui` | `true` | ouvre la fenêtre de Gazebo |
| `rviz` | `false` | ouvre RViz2 sur `/map` et les points du LiDAR colorés |
| `color_mode` | `range` | couleur des points : `range` ou `map` |
| `drive` | `true` | fait errer le robot avec l'arbre de comportement |
| `x`, `y`, `yaw` | `-0.5`, `0.0`, `0.0` | position de départ du robot |

Avec `drive:=false`, le robot reste immobile : la carte ne contient que le premier balayage,
ce qui sert à vérifier le branchement sans lancer l'arbre.

## Colorier les points du LiDAR

Le nœud `scan_colors` transforme `/scan` en nuage de points `sensor_msgs/PointCloud2`
publié sur `/slam/scan_colored`. Il garde le repère du balayage, `base_scan`, et publie en
RGB8 : RViz place les points avec l'arbre TF existant, et le champ de forces ou le SLAM ne
sont pas touchés. Le nœud lit `/scan` avec la même QoS *best effort* que les autres.

Deux modes de couleur sont réglables avec l'argument `color_mode` :

- `range`, le défaut : arc-en-ciel selon la distance, du rouge pour les points proches au
  bleu pour les points lointains ;
- `map` : vert quand le point tombe sur une case occupée de `/map`, orange sur une case
  libre, rouge sur une case inconnue ou tant que la carte ou la TF n'est pas prête. C'est
  le mode à utiliser pour vérifier qu'un retour du LiDAR est bien reconnu comme obstacle.

```bash
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py rviz:=true color_mode:=range
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py rviz:=true color_mode:=map
```

Dans `rviz/slam.rviz`, l'affichage `Colored Lidar` montre `/slam/scan_colored`. L'affichage
`LaserScan` brut sur `/scan` reste présent mais désactivé par défaut, pour pouvoir comparer
les deux en le réactivant.

## Vérifier que tous les obstacles sont cartographiés

Le script `check_obstacles` lit les cotes dans `Simulation/config/arena.yaml`, le même
fichier que celui qui construit l'arène dans Gazebo. Il place les murs, les deux buts avec
leurs poteaux et les quatre pylônes dans le repère `map`, en tenant compte de la pose de
départ du robot (`--x`, `--y`, `--yaw`, par défaut `-0.5`, `0`, `0` comme dans
`arena_slam.launch.py`). Il échantillonne chaque obstacle, compare chaque point à la case
occupée la plus proche et affiche la couverture ainsi que la distance maximale. Il sort en
erreur si un obstacle est couvert à moins de 80 %.

```bash
docker/run.sh ros2 run roscket_slam check_obstacles --x -0.5 --y 0 --yaw 0
```

L'errance aléatoire peut mettre du temps à voir toutes les faces d'un but ; pour un essai
reproductible, on conduit le robot sur un petit parcours avec `drive:=false` puis
`drive_route` :

```bash
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py gui:=false rviz:=false drive:=false
```

Dans un autre terminal :

```bash
docker/run.sh ros2 run roscket_slam drive_route
docker/run.sh ros2 run roscket_slam check_obstacles
```

`drive_route` pilote le robot avec `/odom` et `/cmd_vel` sur un parcours par défaut qui
suppose le départ `(-0.5, 0, 0)` : il passe près des deux buts, de part et d'autre de l'axe
central, puis revient au centre et s'arrête. Ses points de passage sont dans le repère
`odom`, réglables en répétant `--x` et `--y`. La balle n'est pas vérifiée : à 6,7 cm de
haut, elle est sous le plan du LiDAR à 18,2 cm, donc absente de `/scan` par construction.

## Lancer sur le vrai robot

Sur le robot, le driver publie déjà `/scan`, `/odom` et les repères `odom` et
`base_footprint`. Il suffit de lancer le SLAM, avec le même `ROS_DOMAIN_ID` que le robot :

```bash
docker/run.sh ros2 launch roscket_slam slam.launch.py rviz:=true
```

| Argument | Défaut | Rôle |
|---|---|---|
| `use_sim_time` | `false` | passe à `true` sous Gazebo |
| `rviz` | `false` | ouvre RViz2 sur la carte et les points colorés |
| `color_mode` | `range` | couleur des points : `range` ou `map` |
| `slam_params_file` | `config/slam_toolbox.yaml` | paramètres de `slam_toolbox` |

Si le robot publie un autre repère de base que `base_footprint`, on le change dans
`slam_params_file` avec `base_frame`.

## Enregistrer la carte

`slam_toolbox` expose le service `save_map` quand `use_map_saver` vaut `true`. La carte est
écrite au format de `map_server`, celui qu'AMCL lira plus tard : un `.pgm` et un `.yaml`.

```bash
docker/run.sh mkdir -p maps
docker/run.sh ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
    "{name: {data: /ws/maps/arena}}"
```

Le fichier `maps/arena.yaml` donne la résolution, l'origine et les seuils d'occupation. Le
`.pgm` est une image : les murs sont noirs, l'espace libre blanc et l'inconnu gris.

## Pourquoi `arena -> odom` est coupé

Dans `Simulation/launch/arena.launch.py`, un lien fixe place `odom` dans `arena`, le repère
de la vraie position de la balle. Or `slam_toolbox` publie lui-même `map -> odom`. Un repère
ne pouvant avoir qu'un seul parent, `odom` aurait deux parents et l'arbre TF deviendrait
incohérent.

Le lancement de l'arène accepte donc `odom_in_arena:=false`, et `arena_slam.launch.py` le
passe. Sans SLAM, le défaut reste `true` : rien ne change pour les autres démonstrations.

Conséquence : le repère `map` démarre à la pose initiale du robot, pas au centre de
l'arène. Dans notre lancement par défaut, le robot part de `(-0,5 ; 0)` dans `arena`, donc
les murs et les buts apparaissent décalés de `+0,5 m` en x dans `map`. C'est normal : la
carte est dans le repère du robot, pas dans celui du terrain.

## Les paramètres

Le fichier `config/slam_toolbox.yaml` reprend les réglages TurtleBot3 du cours, adaptés à
notre petit terrain et à notre LDS simulé.

| Paramètre | Valeur | Pourquoi |
|---|---|---|
| `resolution` | `0.05` m | une case de 5 cm, assez fine pour les murs et les pylônes |
| `min_laser_range`, `max_laser_range` | `0.12`, `3.5` m | les limites du LDS-01 |
| `map_update_interval` | `1.0` s | la carte se rafraîchit vite dans un terrain de 2 m |
| `transform_publish_period` | `0.02` s | `map -> odom` est publiée à 50 Hz |
| `minimum_time_interval` | `0.1` s | traite chaque balayage à 5 Hz |
| `minimum_travel_distance`, `minimum_travel_heading` | `0.1` m, `0.1` rad | ajoute une pose dès que le robot a assez bougé |
| `mode` | `mapping` | cartographie ; `localization` sert à AMCL plus tard |
| `use_map_saver` | `true` | active le service `save_map` |
| `odom_frame`, `map_frame`, `base_frame` | `odom`, `map`, `base_footprint` | les repères du TurtleBot3 |

Le reste des paramètres règle le recalage (Ceres, corrélations, fermeture de boucle) et
vient du fichier `mapper_params_online_sync.yaml` de `slam_toolbox`.

## Ce qui a été vérifié

Le 22/12/2026, sans fenêtre, avec `arena_slam.launch.py gui:=false rviz:=false
drive:=false color_mode:=map` puis `drive_route` :

- `/scan` arrive à 5 Hz, et `slam_toolbox` enregistre le LiDAR comme « Custom Described
  Lidar » sans erreur.
- `map -> base_footprint` est publiée et suit le robot dans RViz.
- La carte fait 51 × 31 cases à 5 cm après le parcours, avec 249 cases occupées. Les murs,
  les deux buts, leurs poteaux et les quatre pylônes sont présents.
- `check_obstacles` couvre les 20 obstacles attendus à 100 %, avec une distance maximale
  de 0,07 m entre un point attendu et une case occupée.
- `/slam/scan_colored` est publié à 5 Hz en RGB8 dans `base_scan` ; en mode `map`, on
  retrouve bien les trois couleurs occupée, libre et inconnue.

Le 15/12/2026, les essais précédents avaient aussi validé `map -> base_footprint`, et le
service `save_map` qui écrit `arena.pgm` et `arena.yaml` au format `map_server`.

Rien n'a encore été essayé sur le vrai robot.

## Limites connues

- L'odométrie des roues dérive : `slam_toolbox` la corrige par recalage, mais un long
  parcours dans une zone sans relief peut encore glisser.
- La balle et l'adversaire sont des obstacles mobiles : ils laissent des traces dans la
  carte. Elle est faite pour être refaite ou nettoyée avant un match.
- Les pylônes plus bas que le plan du LiDAR, à 18,2 cm, ne sont pas vus. Les nôtres font
  30 cm, donc ils le sont.
- La balle, haute de 6,7 cm, est sous le plan du LiDAR : elle n'apparaît pas dans `/scan`
  ni sur la carte, ce qui est attendu.
- On ne relie pas `map` à `arena` par TF : la carte est dans le repère de départ du robot.
  Pour comparer avec la vraie position dans Gazebo, il faut tenir compte de ce décalage.
- `slam_toolbox` publie `map -> odom` ; il ne faut donc pas lancer en même temps un autre
  nœud qui publie ce même lien, ni AMCL sur la même carte.
