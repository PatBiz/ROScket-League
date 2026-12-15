# TODO du groupe

Le travail est découpé en pistes qui avancent en parallèle : chacun en prend une et
l'avance sans attendre les autres. Ce qui rend ça possible, c'est le contrat entre les
nœuds, décrit dans `docs/architecture.md`. Tant qu'une pièce d'une autre piste n'existe
pas, on la remplace par le substitut indiqué dans la colonne « En attendant ».

Chacun coche ses tâches quand elles sont faites, et complète « À suivre » quand il apprend
quelque chose qui concerne les autres.

## D'abord, pour débloquer tout le monde

- [ ] Fixer dans `Interfaces/` les messages de `/ball/detection` et de `/ball/state`.
  Trois pistes publient ou lisent ces topics, donc c'est la seule tâche à finir avant les
  autres.

## Les pistes

| Piste | En attendant les autres |
|---|---|
| 1. Simulation et mécanique | ne dépend de personne |
| 2. Suivi de la balle | un petit nœud qui simule la balle sans Gazebo, en attendant la piste 1 |
| 3. Comportement | `/ball/state` publié à la main avec `ros2 topic pub`, en attendant la piste 2 |
| 4. Perception | ne dépend de personne |

### 1. Simulation et mécanique

- [ ] Créer le paquet `roscket_description` à partir de l'URDF `turtlebot3_burger_oak_d_pro`
  du dépôt du cours, avec ses maillages, sa licence et son origine. Régler la caméra
  simulée sur 66° de champ horizontal, comme la vraie.
- [ ] Créer le paquet de simulation sous Gazebo Fortress : un monde vide, le robot, le pont
  des topics et un lancement.
- [ ] Ajouter une balle de tennis de 6,7 cm et 57 g, que l'on peut faire rouler à une
  vitesse choisie jusqu'à 1 m/s, et dont Gazebo publie la vraie position.
- [ ] Construire l'arène, d'après les dimensions du terrain réel : bords, deux buts avec
  leurs poteaux et leur fond.
- [ ] Ajouter un second robot dans son propre espace de noms, comme adversaire
  d'entraînement.
- [ ] Dessiner et imprimer un pare-chocs creux, qui garde la balle centrée pendant la
  poussée.
- [ ] Dessiner un support de caméra incliné, si l'essai de la piste 4 le justifie.

### 2. Suivi de la balle

- [ ] Écrire un nœud qui simule une balle qui roule, sans Gazebo, et publie
  `/ball/detection` avec du bruit et des images ratées, ainsi que la vraie position.
  Il permet d'avancer sans attendre la piste 1.
- [ ] Écrire le filtre de Kalman à vitesse constante, qui publie `/ball/state` et garde la
  balle en mémoire quand elle n'est plus vue.
- [ ] Mesurer l'erreur de la position prédite à 0,5 s et à 1 s face à la vraie position.
- [ ] Calculer le point d'interception, le premier point de la trajectoire de la balle que
  le robot peut atteindre à 0,22 m/s, et l'afficher dans RViz2.
- [ ] Quand la balle de la piste 1 existe, brancher le faux détecteur sur sa vraie position
  dans Gazebo, en ne publiant que ce qui est dans le champ de la caméra.
- [ ] Plus tard, localiser le robot sur le terrain, par la carte et AMCL ou par les poteaux.

### 3. Comportement

- [ ] Porter `simulation.launch.py` de Gazebo Classic à Fortress, en partant du monde
  `turtlebot3_world` du dépôt du cours, et vérifier que l'errance tourne toujours sans
  toucher d'obstacle.
- [ ] Ajouter `UpdateWorld` et `UpdateField` sous un nœud `Parallel`, comme dans l'arbre
  validé.
- [ ] Écrire les feuilles de la branche « acquérir » : `BallSeen`, `SearchBall`,
  `ApproachBall`, et `HasBall` tirée de la mémoire de la balle.
- [ ] Écrire les feuilles de la branche « marquer » : `GoalScored`, `FacingGoal`,
  `DribbleToGoal` et `PushIntoGoal`. En simulation, `GoalScored` se tire de la vraie
  position de la balle.

### 4. Perception

- [ ] Écrire le nœud de la caméra OAK, qui publie `/perception/detections` pour le
  benchmark et `/ball/detection` pour le suivi.
- [ ] Incliner la caméra à la main devant `oak_live.sh`, et regarder si la balle reste
  visible au contact et à 2,5 m.

## À la fin, sur le vrai robot

Ces tâches attendent que le robot soit disponible.

- [ ] Lire le middleware du robot avec `echo $RMW_IMPLEMENTATION`, et vérifier que `/scan`
  arrive du robot au PC.
- [ ] Tester la caméra branchée sur le Pi, avec le projecteur et le réseau actifs, et
  mesurer le courant face aux 1,5 A que l'OpenCR fournit au Pi.
- [ ] Faire errer le vrai robot, et relever ce que le LiDAR publie pour un point sans écho.
- [ ] Rejouer la partie 1, puis la partie 2, sur le vrai robot avec la vraie caméra.

## Les démonstrations visées

Chaque démonstration réunit plusieurs pistes. Si l'une bloque, on montre la précédente.

1. Dans Gazebo, le robot immobile suit une balle qui roule et prédit sa trajectoire :
   pistes 1 et 2.
2. Dans Gazebo, le robot cherche la balle, va vers elle et la récupère : pistes 1, 2 et 3.
3. La même chose sur le vrai robot, avec la vraie caméra : à la fin.
4. La balle amenée au but, puis le match contre l'autre groupe : toutes les pistes.

## À suivre

- Hauteur des pylônes de l'aire de jeu : sous 18,2 cm, le plan du LiDAR, il ne les voit pas.
- Avec la caméra horizontale à 14,2 cm du modèle du cours, la balle sort de l'image à moins
  d'environ 15 cm. Sans support incliné, `HasBall` viendra de la mémoire de la balle.
- Le Pi, le LiDAR et la caméra risquent de dépasser les 1,5 A que l'OpenCR fournit au Pi.
- Deux LiDAR face à face pourraient se gêner : à essayer.
- Le dépôt est public : l'autre groupe peut lire notre code.

## Fait

- [x] Environnement ROS2 Humble commun dans `docker/`, avec BehaviorTree.CPP v4.
- [x] Arbre de comportement qui erre sans rien toucher, et champ de forces d'Arkin, vérifiés
  en simulation sous Gazebo Classic.
- [x] Message `FieldCommand`, la consigne de l'arbre pour le champ de forces.
- [x] Arbre complet validé par le groupe, décrit dans `docs/architecture.md`.
