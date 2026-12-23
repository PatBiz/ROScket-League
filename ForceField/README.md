# ForceField : le champ de forces d'Arkin

Le paquet ROS2 `roscket_force_field` pilote les roues. Chaque schéma moteur activé par
l'arbre de comportement donne un vecteur dans le repère du robot, et le robot suit la somme
de ces vecteurs. C'est la fusion de commandes des schémas moteurs d'Arkin, vue dans le
cours *Robotics Architectures*.

## Les entrées et la sortie

| Topic | Sens | Contenu |
|---|---|---|
| `/scan` | entrée | balayage du LiDAR |
| `/force_field/command` | entrée | consigne de l'arbre, message `roscket_interfaces/FieldCommand` |
| `/cmd_vel` | sortie | vitesse des roues, 10 fois par seconde |
| `/force_field/field/sum` | sortie | champ total en flèches RViz2, sur une grille autour du robot |

La consigne donne le poids de chaque schéma en m/s, et zéro le désactive. Elle peut aussi
imposer une vitesse, ce que l'arbre utilise pour arrêter le robot ou le dégager.

Sans consigne ou sans balayage depuis 0,5 s, le robot s'arrête. Un arbre planté ou un
LiDAR débranché ne laisse donc jamais la dernière vitesse active.

## Les schémas

- **Répulsion** : chaque obstacle à moins de 0,5 m repousse le robot avec une force en
  gain / d², comme dans le cours. Le LiDAR est découpé en 36 secteurs, et seul le point le
  plus proche de chaque secteur compte. Sinon, un mur vu comme 40 points pousserait 40 fois
  plus fort qu'un pylône. La force s'annule à 0,5 m au lieu de sauter.
- **Errance** : un cap tiré au hasard à 0,8 rad au plus du cap actuel, gardé 2 à 5 s. Il
  est gardé dans le repère `odom`, pour que le robot roule droit entre deux tirages au lieu
  de tourner en rond. Un nouveau cap est tiré après chaque dégagement imposé par l'arbre.
- **Attraction** : vers la cible de la consigne, constante de loin et décroissante à moins
  de 0,3 m, pour que le robot s'arrête dessus. Elle servira à aller vers la balle.

Le robot ne peut pas glisser de côté. Il tourne vers le vecteur résultant et n'avance que de
la part du vecteur alignée avec son axe, jamais en marche arrière. Les vitesses sont
plafonnées à 0,2 m/s et 1,5 rad/s, sous les maxima du Burger.

## Visualisation du champ

Le nœud publie le champ sous forme de flèches sur une grille centrée autour du robot,
dans le repère `field_frame` (`odom` par défaut). La grille garde des positions fixes dans
ce repère et ne tourne pas avec le robot. Chaque schéma a son topic `MarkerArray` :

| Topic | Champ |
|---|---|
| `/force_field/field/repulsion` | répulsion des obstacles |
| `/force_field/field/wander` | errance |
| `/force_field/field/attraction` | attraction vers la cible |
| `/force_field/field/sum` | somme des schémas actifs |

Chaque flèche va du jaune au rouge selon la norme du vecteur : jaune pour un vecteur
faible, rouge dès `field_color_max` (0,3 m/s par défaut). La couleur est donc une échelle
de force, pas une couleur par schéma.

En chaque point de la grille, la répulsion applique la même règle que le robot : seul le
point du LiDAR le plus proche de chaque secteur compte, à moins de `influence_distance`.
La grille fait un pas de `field_grid_resolution` (0,3 m par défaut, soit 7 × 5 flèches)
sur `field_half_width` × `field_half_height` autour du robot. La longueur d'une flèche
vaut `field_arrow_scale` mètre par unité de vecteur, plafonnée à `field_max_length`. Les
marqueurs vivent 0,25 s et sont supprimés quand le nœud s'arrête ou perd `/scan`.

Dans RViz2, seul le champ total est affiché par défaut ; les trois autres couches sont
désactivées dans les configurations du dépôt et s'affichent avec les cases Displays >
Force field repulsion/wander/attraction. Les obstacles ne sont pas dessinés par le champ.
`/scan` reste affiché en rouge comme secours ; quand `scan_colors` tourne, le nuage
`/slam/scan_colored` est dessiné par-dessus. Pour voir le champ et les points colorés
ensemble dans l'arène :

```bash
docker/run.sh ros2 launch roscket_slam arena_slam.launch.py rviz:=true
```

Dans les lancements sans SLAM (`simulation.launch.py rviz:=true`,
`wander.launch.py rviz:=true`, `arena.launch.py rviz:=true`), le balayage reste visible
via LaserScan, et le nuage coloré apparaît dès que `scan_colors` tourne.

## Les paramètres

| Paramètre | Défaut | Rôle |
|---|---|---|
| `influence_distance` | 0,5 m | distance au-delà de laquelle un obstacle ne repousse plus |
| `sector_count` | 36 | nombre de secteurs du LiDAR |
| `slow_radius` | 0,3 m | rayon où l'attraction décroît |
| `turn_gain` | 2,0 | vitesse de rotation par radian d'écart |
| `max_linear`, `max_angular` | 0,2 m/s, 1,5 rad/s | plafonds de vitesse |
| `wander_min_period`, `wander_max_period` | 2 s, 5 s | durée d'un cap d'errance |
| `wander_max_angle` | 0,8 rad | écart maximal d'un nouveau cap |
| `repulsion_gain_scale`, `attraction_gain_scale` | 1,0 | multiplicateurs des gains de schéma, entre 0 et 10 |
| `field_frame` | `odom` | repère des flèches du champ |
| `field_grid_resolution` | 0,3 m | pas de la grille de flèches |
| `field_half_width`, `field_half_height` | 1,0 m, 0,75 m | demi-étendue de la grille autour du robot |
| `field_arrow_scale` | 0,8 m | longueur de flèche par unité de vecteur |
| `field_max_length` | 0,2 m | longueur maximale d'une flèche |
| `field_color_max` | 0,3 m/s | norme à partir de laquelle la flèche est rouge |
| `scan_timeout`, `command_timeout` | 0,5 s | âge au-delà duquel le robot s'arrête |
| `robot_frame`, `odom_frame` | `base_footprint`, `odom` | repères du robot |

Les paramètres sont dans `config/force_field.yaml`, chargé par `wander.launch.py`
(argument `force_field_params_file`). Les gains des schémas viennent de l'arbre par
`/force_field/command` ; les deux échelles les multiplient. Elles se règlent au lancement
dans le YAML, ou à chaud sans redémarrer :

```bash
docker/run.sh ros2 param set /force_field repulsion_gain_scale 1.5
```

Une échelle nulle désactive le schéma même si l'arbre l'active, et une valeur hors de
[0, 10] ou non finie est refusée.
