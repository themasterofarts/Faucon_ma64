# Faucon Drone — Axiom

Ce package intègre le modèle X500 d’Axiom-FC au monde Gazebo de Faucon et fait le pont entre Gazebo et ROS 2.

> **État : expérimental. Le drone ne vole pas encore de façon contrôlée.** Le cœur C contient des briques de firmware, mais elles ne sont pas intégrées dans une boucle de vol ROS 2. Le mixer et le profil de test actuels envoient des commandes moteur en boucle ouverte : le drone peut monter brièvement, dériver, basculer puis tomber. **Simulation uniquement, pas de test sur un drone réel.**

## Ce qui est intégré

- Modèle X500 dans le monde Gazebo `virtual_maize_field`.
- Pont de capteurs vers `/axiom/imu`, `/axiom/air_pressure`, `/axiom/magnetometer` et `/axiom/navsat/fix`.
- Commandes moteur de ROS vers Gazebo sur `/axiom/motor_speed` (`actuator_msgs/msg/Actuators`, vitesses en rad/s).
- Mixer quadrirotor FLU dans le sous-module `axiom-fc`; nœud de test ROS 2 dans ce package.

Les TF propres aux capteurs du drone ne sont pas encore intégrées au pont ROS.

## Démarrer Faucon et Gazebo

Depuis la racine du dépôt Faucon, après avoir sourcé l’installation ROS 2 :

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
./faucon/launch_full.sh
```

Le script compile le workspace et lance le monde Gazebo, le robot mobile, la navigation et le pont ROS du drone.

## Vérifications rapides

Dans un autre terminal, sourcer le workspace puis vérifier les topics et les capteurs :

```bash
source install/setup.bash
ros2 topic list | grep '^/axiom/'
ros2 topic echo --once /axiom/imu
ros2 topic echo --once /axiom/navsat/fix
ros2 topic info --verbose /axiom/motor_speed
```

Exécuter les tests du mixer C sans lancer Gazebo :

```bash
cd faucon_drone/axiom-fc
make test
```

## Test moteur en simulation

Avec le monde Faucon/Gazebo déjà démarré, lancer le profil de décollage dans un autre terminal :

```bash
source install/setup.bash
ros2 run faucon_drone axm_mixer_test_node --ros-args \
  -p simulation_only_acknowledged:=true \
  -p enable_actuator_output:=true \
  -p test_axis:=takeoff
```

Le profil donne une brève poussée, freine la montée, maintient le stationnaire environ trois secondes, puis coupe les moteurs. **Le drone retombera alors au sol.** Les modes `test_axis:=roll`, `pitch`, `yaw` et `all` fonctionnent également en boucle ouverte.