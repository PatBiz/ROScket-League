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
