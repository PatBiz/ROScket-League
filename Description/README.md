# Description : le modèle du robot

Le paquet ROS2 `roscket_description` décrit notre TurtleBot3 Burger, avec son LiDAR
LDS-01 et une caméra OAK-D Pro. Il sert à la simulation, et servira sur le vrai robot à
publier les repères fixes, dont celui de la caméra.

## Origine

L'URDF vient de `projects/turtlebot3_descriptions/urdf/turtlebot3_burger_oak_d_pro.urdf`
du dépôt du cours, `gerald-rocher/Turtlebot3` au commit `dc3b8a4`, lui-même tiré du
TurtleBot3 de ROBOTIS. Les maillages de `meshes/` sont ceux de ce dépôt, limités à ceux
que le modèle utilise. Le dépôt du cours est sous Apache-2.0, dont le texte est dans
`LICENSE`.

Nos modifications :

- Le modèle est un xacro, pour régler la caméra par des arguments.
- La caméra est inclinée vers le bas, sans support pour l'instant : elle pivote sur son
  centre, à la place qu'elle avait dans le cours. Le support du cours reste dessiné en
  attendant le nôtre.
- La caméra couleur a 66° de champ horizontal en 640 × 480, comme la vraie, au lieu de
  60°. Elle tourne à 15 Hz au lieu de 30, et son plan proche passe de 10 à 2 cm pour voir
  la balle au contact.
- Le repère optique `camera_color_optical_frame` suit la REP 103 : x vers la droite de
  l'image, y vers le bas, z dans l'axe de visée. Celui du cours avait x à gauche et y en
  haut, ce qui inverse toute projection d'un pixel.
- La caméra de profondeur est coupée par défaut. Activée, elle suit la stéréo de la vraie
  caméra : 80° de champ en 640 × 400, rien sous 20 cm.

## Les arguments

| Argument | Défaut | Rôle |
|---|---|---|
| `camera_pitch` | `28.0` | inclinaison de la caméra sous l'horizon, en degrés |
| `camera_height` | `0.1425` | hauteur de l'objectif au-dessus du sol, en mètres |
| `camera_forward` | `0.0925` | avance de l'objectif devant l'axe des roues, en mètres |
| `camera_rate` | `15` | images par seconde en simulation |
| `depth_camera` | `false` | simule aussi la caméra de profondeur |

Les 28° viennent de l'exigence N23 du projet Edge Computing : voir la balle au contact et
loin. Avec le champ vertical simulé de 52° et l'objectif à 14,25 cm du sol, la balle est
entière dans l'image de 12,5 cm à 2 m de l'objectif, et son centre reste visible jusqu'à
3 m. Ces valeurs ont été vérifiées sur des images de Gazebo.

## Lancer

```bash
docker/run.sh ros2 launch roscket_description description.launch.py camera_pitch:=20.0
```

Ce lancement ne fait que publier le modèle et ses repères. La simulation complète est
dans `Simulation/`.

## Les repères de la caméra

| Repère | Orientation | Usage |
|---|---|---|
| `camera_link` | x devant, z en haut, incliné de `camera_pitch` | caméra de profondeur |
| `camera_color_optical_frame` | REP 103, z dans l'axe de visée | image couleur et `camera_info` |
| `oak_d_pro_camera` | celle du maillage | dessin seulement |
