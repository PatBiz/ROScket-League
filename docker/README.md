# ROS2 Humble dans Docker

Le robot tourne en ROS2 Humble, qui n'a de paquets que pour Ubuntu 22.04. Sur un PC en
Ubuntu 24.04, on fait donc tourner Humble dans Docker. Tout le groupe utilise la même
image, pour que chacun ait exactement le même environnement.

## Installer Docker, une seule fois

```bash
sudo apt install docker.io docker-buildx
sudo usermod -aG docker $USER
```

Il faut ensuite se déconnecter puis se reconnecter pour que le groupe `docker` soit pris en
compte. En attendant, on peut préfixer les commandes par `sg docker -c "..."`. Être dans ce
groupe revient à avoir les droits root sur la machine.

Attention au pare-feu : certaines distributions l'activent par défaut alors qu'Ubuntu
ne le fait pas. `ufw` jette alors sans rien dire le multicast de la découverte DDS,
si bien que les nœuds ne se voient plus que par la boucle locale : deux conteneurs ne se
parlent pas, et le robot reste invisible. Si `ros2 topic list` reste vide alors que le robot
est allumé, ou si `ROS_LOCALHOST_ONLY=1` fait soudain communiquer les nœuds, autoriser le
multicast et l'UDP du réseau local, en remplaçant `10.0.0.0/8` par le sous-réseau du Wi-Fi :

```bash
sudo ufw allow in proto udp to 239.0.0.0/8
sudo ufw allow from 10.0.0.0/8 to any proto udp
```

## Construire l'image

```bash
docker/build.sh
```

L'image s'appelle `roscket-humble`. Elle part de `osrf/ros:humble-desktop-full` et ajoute
TurtleBot3, sa simulation sous Gazebo Classic, le driver de la caméra OAK, BehaviorTree.CPP
v4, `slam_toolbox`, `foxglove_bridge` et Cyclone DDS. Elle pèse environ 6,5 Go. Le cache de
`rosdep` y est déjà à jour. Elle reprend votre UID et votre GID, pour que les fichiers créés
dans le dépôt vous appartiennent et non à root.

Chaque commande passe par `entrypoint.sh`, qui charge `env.sh` : ROS2, l'environnement de
Gazebo et le workspace s'il est compilé. `env.sh` coupe aussi la base de modèles en ligne de
Gazebo. Sans ça, Gazebo tente de télécharger les modèles qu'il ne trouve pas, et le robot
n'apparaît jamais.

## Lancer un conteneur

```bash
docker/run.sh
```

Le script ouvre un shell dans `/ws`, qui est la racine du dépôt : le code reste sur votre
machine. On peut ouvrir autant de conteneurs que de terminaux. Le script accepte aussi une
commande, par exemple `docker/run.sh ros2 topic list`.

La racine du dépôt sert de workspace ROS2. `colcon` y trouve seul chaque paquet, et y range
`build/`, `install/` et `log/`, que git ignore. On compile tout depuis la racine :

```bash
docker/run.sh colcon build
```

`ROS_DOMAIN_ID` vaut 0 par défaut, comme dans ROS. Il doit être identique à celui du robot :

```bash
ROS_DOMAIN_ID=12 docker/run.sh
```

Le middleware est Cyclone DDS, comme dans le cours, et le robot doit utiliser le même. On
vérifie le sien avec `echo $RMW_IMPLEMENTATION`. S'il était en Fast DDS, on suivrait avec :

```bash
RMW_IMPLEMENTATION=rmw_fastrtps_cpp docker/run.sh
```

## Ce que fait run.sh

| Option | Pourquoi |
|---|---|
| `--net=host` | La découverte DDS passe par du multicast, que le réseau Docker par défaut ne transmet pas. Sans cette option, le conteneur ne voit pas le robot. |
| `--ipc=host` | Fast DDS utilise la mémoire partagée entre nœuds d'une même machine. Sans cette option, les nœuds se découvrent mais aucune donnée ne passe. Cyclone DDS ne s'en sert pas par défaut, mais l'option reste utile si l'on revient à Fast DDS. |
| `--init` | Le PID 1 d'un conteneur ignore les signaux qu'il ne gère pas. Sans cette option, Ctrl-C n'arrête pas le conteneur. |
| `TINI_KILL_PROCESS_GROUP=1` | `ros2 run` lance le nœud comme sous-processus et attend qu'il reçoive lui-même le signal. Sans cette variable, Ctrl-C n'atteint que `ros2 run` et le nœud continue. |
| `DISPLAY` et `/tmp/.X11-unix` | RViz et Gazebo s'affichent par X11, à travers XWayland sous Wayland. `xhost +local:` autorise les clients locaux. |
| `/dev/dri` | Gazebo utilise la carte graphique. Sans elle, le rendu se fait au processeur et la simulation rame. |

## Vérifier que tout marche

1. Dans deux terminaux, `docker/run.sh ros2 run demo_nodes_cpp talker` puis
   `docker/run.sh ros2 run demo_nodes_cpp listener`. Le second doit afficher les messages du
   premier.
2. `docker/run.sh rviz2` ouvre la fenêtre de RViz.
3. `docker/run.sh ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` ouvre le monde
   TurtleBot3 dans Gazebo. Dans un autre terminal, `docker/run.sh ros2 topic hz /scan` doit
   donner environ 5 Hz.
4. `foxglove_bridge` écoute sur `ws://localhost:8765` quand on le lance, ce qui permet de
   brancher Foxglove depuis le PC.
5. Sur le même réseau que le robot allumé et avec le même `ROS_DOMAIN_ID`,
   `docker/run.sh ros2 topic list --no-daemon --spin-time 5` doit montrer `/scan`. Les
   options laissent cinq secondes à la découverte DDS : un conteneur neuf répondrait sinon
   avant d'avoir vu le robot.

## Quand des nœuds ne se voient plus en Fast DDS

Ce problème ne concerne que Fast DDS. Avec `--ipc=host`, il place sa mémoire partagée dans `/dev/shm` de l'hôte. Un
conteneur tué brutalement, par `docker kill` ou une fermeture forcée, y laisse des segments
orphelins, et les nœuds suivants peuvent ne plus recevoir aucun message. On les supprime
avec :

```bash
docker/run.sh fastdds shm clean
```

Pour l'éviter, arrêtez les nœuds avec Ctrl-C plutôt qu'en tuant le conteneur.
