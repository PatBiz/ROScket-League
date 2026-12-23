# BehaviorTree : l'arbre de comportement du robot

Le paquet ROS2 `roscket_bt` décide de ce que fait le robot. Il ne pilote pas les roues :
il envoie une consigne au champ de forces de `ForceField/`, qui calcule la vitesse. C'est
l'architecture hybride du cours *Robotics Architectures* : l'arbre décide de la tâche, et
les schémas moteurs d'Arkin réagissent aux obstacles.

L'arbre est écrit avec BehaviorTree.CPP v4. Sa structure est dans `trees/wander.xml`, et le
C++ ne définit que les feuilles. On modifie donc l'arbre sans recompiler.

## L'arbre actuel

Pour l'instant, le robot erre sur le terrain sans rien toucher.

```
ReactiveFallback, réévalué à chaque tick, 10 fois par seconde
├── Sequence « blind »
│   ├── ScanLost          aucun /scan reçu depuis 0,5 s
│   └── Stop              vitesse nulle
├── Sequence « stuck »
│   ├── Stuck             le robot a bougé de moins de 3 cm et 0,2 rad en 2 s
│   └── TurnToOpenSpace   tourne sur place 1,5 s vers le côté le plus dégagé
└── Wander                errance et répulsion dans le champ de forces
```

L'évitement n'est pas une branche de l'arbre. La répulsion reste active dans le champ de
forces pendant que le robot erre, et les deux vecteurs s'additionnent.

La branche « stuck » traite le défaut connu des champs de potentiel : quand les vecteurs
s'annulent, le robot s'arrête dans un minimum local. L'arbre le voit à l'odométrie et fait
tourner le robot vers l'espace libre. La `Sequence` n'est pas réactive, pour que la rotation
aille à son terme une fois commencée.

`Wander` est une action synchrone qui réécrit la consigne à chaque tick. Un
`ReactiveFallback` de BehaviorTree.CPP v4 n'accepte qu'un enfant asynchrone, sinon il lève
une exception : seules les manœuvres limitées dans le temps, comme `TurnToOpenSpace`, sont
asynchrones.

## Lancer

Depuis la racine du dépôt, on compile, puis on lance la simulation dans le monde
`turtlebot3_world`, dont les piliers servent d'obstacles :

```bash
docker/run.sh colcon build
```

```bash
docker/run.sh ros2 launch roscket_bt simulation.launch.py rviz:=true
```

| Argument | Défaut | Effet |
|---|---|---|
| `gui` | `true` | ouvre la fenêtre de Gazebo |
| `rviz` | `false` | ouvre RViz2 avec le champ de forces, le LiDAR et le modèle |
| `tree_file` | `trees/wander.xml` | arbre à charger |
| `force_field_params_file` | `force_field/config/force_field.yaml` | paramètres du champ de forces |

Gazebo montre le monde tel qu'il est, et RViz2 montre ce que le robot perçoit : le
balayage du LiDAR, le modèle et les repères.

Sur le vrai robot, on lance seulement les deux nœuds, avec le même `ROS_DOMAIN_ID` que lui :

```bash
docker/run.sh ros2 launch roscket_bt wander.launch.py rviz:=true
```

Pour suivre l'arbre en direct, Groot2 se connecte au port 1667 de la machine qui fait
tourner `behavior_tree`. Ce port se change avec le paramètre `groot_port`.

## Ce qui a été vérifié

Le 08/12/2026, en simulation sans fenêtre :

- En 180 s, le robot a parcouru 22 m et visité 47 cases de 50 cm. Il ne s'est jamais
  approché à moins de 23 cm d'un pilier, d'après sa position réelle dans Gazebo, et le
  LiDAR n'a jamais vu d'obstacle à moins de 31 cm.
- Avec l'errance coupée, la branche « stuck » s'est déclenchée 9 fois en 30 s, le rythme
  attendu de 2 s d'attente et 1,5 s de rotation.
- Sans `/scan`, l'arbre demande une vitesse nulle.
- Quand l'arbre s'arrête, le champ de forces arrête le robot au bout de 0,5 s.

Rien n'a encore été essayé sur le vrai robot.

## Limites connues

- `Stuck` se fie à l'odométrie des roues. Un robot bloqué contre un mur dont les roues
  patinent semble avancer, et la branche ne se déclenche pas.
- On suppose que le LDS réel publie 0 pour un point sans écho, alors que Gazebo publie
  l'infini. Il faut le vérifier sur un vrai `/scan`.
