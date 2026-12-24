#!/usr/bin/env bash
# faucon/launch_full.sh — lance la base + navigation

set -e
set -o pipefail

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WS_DIR="$( cd "${SCRIPT_DIR}/.." && pwd )"
cd "${WS_DIR}"

echo "Workspace : ${WS_DIR}"

use_mini=false

for arg in "$@"; do
    case $arg in
        use_mini=*)
            use_mini="${arg#*=}"
            ;;
        *)
            echo "Argument inconnu : $arg"
            exit 1
            ;;
    esac
done

if [[ "$use_mini" != "true" && "$use_mini" != "false" ]]; then
    echo "Erreur : use_mini doit être true ou false (valeur reçue : $use_mini)"
    exit 1
fi

echo "Compilation (colcon build)…"
colcon build --base-paths . faucon_drone/axiom-fc/sim/axiom_ros_bridge \
    --symlink-install --event-handlers console_direct+ --parallel-workers "$(nproc)"
echo "Build terminé."

source "${WS_DIR}/install/setup.bash"

# Gazebo doit hériter du chemin des modèles d'Axiom avant que le serveur ne démarre.
AXIOM_GAZEBO_MODELS="${WS_DIR}/faucon_drone/axiom-fc/sim/models/gazebo"
if [[ ! -d "${AXIOM_GAZEBO_MODELS}/x500" ]]; then
    echo "Erreur : modèles Gazebo Axiom introuvables dans ${AXIOM_GAZEBO_MODELS}"
    exit 1
fi
export GZ_SIM_RESOURCE_PATH="${AXIOM_GAZEBO_MODELS}${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

# Lancement de la base en arrière-plan
echo "Lancement base : ros2 launch faucon_base_desc view.launch.py use_sim_time:=true use_mini:=${use_mini}"
ros2 launch faucon_base_desc view.launch.py use_sim_time:=true use_mini:="${use_mini}" &
BASE_PID=$!

echo "Lancement des ponts ROS du drone Axiom"
ros2 launch faucon_drone axiom_sil.launch.py &
DRONE_PID=$!

# Lancement de la navigation
echo "Lancement navigation : ros2 launch faucon_navigation faucon_nav.launch.py use_sim_time:=true"
ros2 launch faucon_navigation faucon_nav.launch.py use_sim_time:=true &
NAV_PID=$!

echo "Faucon complet lancé (base PID=${BASE_PID}, drone PID=${DRONE_PID}, nav PID=${NAV_PID})"
echo "Ctrl+C pour arrêter les processus."

trap "echo 'Arrêt en cours…'; kill ${BASE_PID} ${DRONE_PID} ${NAV_PID} 2>/dev/null; wait" SIGINT SIGTERM

wait ${BASE_PID} ${DRONE_PID} ${NAV_PID}
