# Architecture du robot

Ce document fixe ce que le groupe a décidé : comment le robot est découpé en nœuds, ce
que chaque nœud publie, et l'arbre de comportement visé. Toute modification du contrat
entre les nœuds passe par une PR relue par le responsable de chaque lot concerné.

## Le principe

L'architecture est hybride, sur le modèle d'AuRA vu en cours. Un arbre de comportement
décide de la tâche : chercher la balle, aller vers elle, l'amener au but. Un champ de
forces, d'après les schémas moteurs d'Arkin, pilote les roues : il additionne une
attraction vers la cible choisie par l'arbre et une répulsion des obstacles vus par le
LiDAR. L'évitement n'est donc jamais coupé, quelle que soit la tâche.

On ne calcule pas de trajectoire complète. Sur un petit terrain, avec un adversaire qui
bouge, un chemin calculé est périmé en une seconde. L'arbre recalcule une cible dix fois
par seconde, et le champ de forces trace le chemin vers elle.

## Les nœuds et les topics

Chaque nœud publie son résultat sur son propre topic, et chacun lit ce dont il a besoin.
On n'assemble pas tout dans un vecteur d'état unique : le champ de forces a besoin du
balayage brut du LiDAR, une caméra débranchée ne doit pas couper le LiDAR, et chaque
donnée doit garder son heure de mesure.

| Topic | Type | Publié par | Lu par | État |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | LiDAR ou Gazebo | champ de forces, arbre, SLAM | existe |
| `/odom` | `nav_msgs/Odometry` | robot ou Gazebo | suivi, arbre, SLAM | existe |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM | RViz, AMCL | existe |
| `/slam/scan_colored` | `sensor_msgs/PointCloud2` | SLAM (`scan_colors`) | RViz | existe |
| `/rgb_camera/image` | `sensor_msgs/Image` | Gazebo, plus tard la caméra | perception, faux détecteur | existe en simulation |
| `/sim/ball/pose` | `geometry_msgs/PoseStamped` | Gazebo seulement | mesure de l'erreur du suivi | existe en simulation |
| `/perception/detections` | `vision_msgs/Detection2DArray` | perception | benchmark Edge Computing | à faire |
| `/ball/detection` | à fixer, proposé `geometry_msgs/PointStamped` | perception, ou faux détecteur en simulation | suivi | à faire |
| `/ball/state` | à fixer, proposé un message `roscket_interfaces/BallState` | suivi | arbre | à faire |
| `/opponent/detection` | à fixer | perception ou LiDAR | arbre, champ de forces | plus tard |
| `/game/state` | à fixer | arbitre | arbre | plus tard |
| `/force_field/command` | `roscket_interfaces/FieldCommand` | arbre | champ de forces | existe |
| `/cmd_vel` | `geometry_msgs/Twist` | champ de forces | robot ou Gazebo | existe |

Quelques règles valent pour tous les topics :

- `header.stamp` donne l'instant de la mesure, l'image ou le balayage, pas celui de la
  publication. Le filtre de Kalman et la mesure de latence en ont besoin.
- Les positions sont dans un repère nommé dans `header.frame_id`, et tf fait les
  conversions.
- Un nœud qui lit un topic vérifie que la donnée est récente. Le champ de forces arrête le
  robot sans `/scan` ni consigne depuis 0,5 s.

La cartographie est confiée à `slam_toolbox`, le nœud standard de ROS2, plutôt qu'à un nœud
maison : il publie `/map` et le lien TF `map -> odom`, qui corrige la dérive de l'odométrie.
Il lit `/scan` et la TF `odom -> base_footprint`, et ne s'insère pas dans la boucle de
contrôle. Plus tard, AMCL prendra le relais sur une carte sauvegardée et publiera le même
lien `map -> odom` ; il faudra alors arrêter `slam_toolbox`. En simulation, `arena -> odom`
est coupé quand le SLAM tourne, sinon `odom` aurait deux parents.

## L'arbre de comportement

L'arbre est écrit avec BehaviorTree.CPP v4, dont Groot2 permet de suivre l'exécution en
direct. Voici l'arbre visé, validé par le groupe.

```
Parallel : percevoir, décider, agir
├── UpdateWorld                        cartographie
├── KeepRunningUntilFailure
│   └── ?* décision
│       ├── → stuck
│       │   ├── Stuck                  pas bougé en 2 s
│       │   └── TurnToOpenSpace        vers l'espace libre
│       ├── ?* marquer, partie 2
│       │   ├── GoalScored             compté par l'arbitre
│       │   └── →* aller marquer
│       │       ├── HasBall            balle au pare-chocs
│       │       ├── ?* devant le but
│       │       │   ├── FacingGoal     aligné, à 40 cm
│       │       │   └── DribbleToGoal  adversaire évité
│       │       └── PushIntoGoal       répulsion réduite
│       └── ?* acquérir, partie 1
│           ├── HasBall                balle au pare-chocs
│           └── →* aller chercher
│               ├── ?* trouver
│               │   ├── BallSeen       vue il y a 1 s
│               │   └── SearchBall     errance
│               └── ApproachBall       attraction
└── UpdateField                        champ d'Arkin
```

`→` est une Sequence, `?` un Fallback, et l'étoile en marque la version réactive, qui
réévalue ses enfants à chaque tick.

- Le `Parallel` tique ses trois enfants dans l'ordre, au même tick : il range l'état du
  monde, décide, puis envoie la consigne. Il ne retique pas un enfant qui a fini : c'est
  pourquoi `UpdateWorld` et `UpdateField` répondent toujours RUNNING, et la décision est
  enveloppée dans `KeepRunningUntilFailure`.
- « marquer » et « acquérir » testent d'abord leur but, puis développent ce qu'il faut
  pour l'atteindre. Sans `GoalScored` en tête, un robot qui perd la balle au moment du but
  repartirait la chercher au fond des cages. Sans `HasBall` en tête, un robot qui tient la
  balle dans l'angle mort de la caméra repartirait la chercher.
- Le robot ne tire pas : il pousse la balle avec son pare-chocs jusqu'au fond du but.
  `PushIntoGoal` réduit la répulsion, sinon les poteaux arrêteraient le robot à l'entrée
  du but.

Aujourd'hui, seule une première version tourne : un Fallback réactif entre « blind »,
« stuck » et « Wander », décrit dans `BehaviorTree/README.md`.

## Les choix et leurs raisons

- La simulation tourne sous Gazebo Fortress, comme le cours. Le robot vient de l'URDF
  `turtlebot3_burger_oak_d_pro` du dépôt du cours, `gerald-rocher/Turtlebot3`, sous
  Apache-2.0, copié dans `Description/` pour pouvoir le modifier.
- Le repère de l'image couleur, `camera_color_optical_frame`, suit la REP 103 : x vers la
  droite, y vers le bas, z dans l'axe de visée. Projeter un pixel avec tf et
  `camera_info` donne donc le bon point.
- `/sim/ball/pose` n'existe qu'en simulation. Le suivi ne le lit jamais : il sert à
  mesurer son erreur, et au faux détecteur à fabriquer des mesures.
- De Nav2, on ne prendra que `map_server` et AMCL, pour localiser le robot dans la partie
  2. Ses contrôleurs feraient l'évitement à la place du champ de forces.
- Dans BehaviorTree.CPP v4, un nœud réactif lève une exception si plusieurs de ses enfants
  répondent RUNNING. Les actions qui règlent le champ de forces sont donc synchrones et
  réécrivent la consigne à chaque tick ; seules les manœuvres limitées dans le temps sont
  asynchrones.
- Le défaut connu des champs de forces est le minimum local, quand l'attraction et la
  répulsion s'annulent. L'errance garde un peu de hasard, et la branche « stuck » dégage le
  robot quand il ne bouge plus.
