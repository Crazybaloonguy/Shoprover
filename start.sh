#!/bin/bash
#
# Startet den Shoprover: LiDAR, Antrieb, Nav2 und die Fernsteuerung für den
# Web-Leitstand (mode_manager, loop_node, config_server).
#
#   ./start.sh                 # alles
#   ./start.sh jazzy           # ROS-Distro vorgeben
#   CONTROL=0 ./start.sh       # ohne Fernsteuerung (UWB/Loop von Hand starten)
#   INITIAL_MODE=uwb UWB_FOLLOW_MODE=hybrid ./start.sh   # gleich losfolgen
#   NAV2=rpp ./start.sh        # Regulated Pure Pursuit statt MPPI (nav2_amcl_new.yaml)
#   MAP=shoprover ./start.sh   # andere Karte aus map/ (Standard: semcon)
#
# Karte im laufenden Betrieb wechseln (ohne Neustart): ./change_map.sh <name>
#
# Der Web-Leitstand läuft auf dem PC (DockerDemoRover/docker-compose.pc.yml). Die Daten
# holt er über die Zenoh-Bridge, die als eigener Dienst auf dem Pi läuft (install.sh,
# systemctl status zenoh-bridge-ros2dds) – start.sh muss dafür nichts tun.
#
# Modi (Stopp, Manuell, UWB folgen, Loop) werden im Web-Leitstand gewählt oder mit
#   ros2 topic pub --once /rover/set_mode std_msgs/String "data: loop"
# uwb.launch.py und loop.launch.py NICHT zusätzlich von Hand starten, solange
# CONTROL=1: der mode_manager startet und beendet sie.

# Ordner des Skripts = Repo-Root
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$REPO_DIR/ros2_ws"
CONFIG="$REPO_DIR/config"
# Nav2-Konfiguration: NAV2=mppi (Standard, MPPI-Controller) oder NAV2=rpp (Regulated Pure
# Pursuit, nav2_amcl_new.yaml) oder ein Dateiname in config/. Das ist auch die Datei, in die
# der Web-Leitstand Nav2-Einstellungen schreibt.
NAV2="${NAV2:-mppi}"
case "$NAV2" in
    mppi) NAV2_PARAMS="$CONFIG/nav2_mppi.yaml" ;;
    rpp)  NAV2_PARAMS="$CONFIG/nav2_amcl_new.yaml" ;;
    /*)   NAV2_PARAMS="$NAV2" ;;
    *)    NAV2_PARAMS="$CONFIG/$NAV2" ;;
esac
if [ ! -f "$NAV2_PARAMS" ]; then
    echo "FEHLER: Nav2-Konfiguration $NAV2_PARAMS nicht gefunden (NAV2=mppi|rpp|<datei>)."
    exit 1
fi
echo ">>> Nav2-Konfiguration: $NAV2_PARAMS"

# Karte: MAP=semcon (Standard) oder ein anderer Name aus map/ (MAP=shoprover) oder ein
# Pfad zu einer .yaml. Alle Karten anzeigen: ls map/*.yaml
MAP="${MAP:-semcon}"
case "$MAP" in
    /*)      MAP_FILE="$MAP" ;;
    *.yaml)  MAP_FILE="$REPO_DIR/map/$MAP" ;;
    *)       MAP_FILE="$REPO_DIR/map/$MAP.yaml" ;;
esac
if [ ! -f "$MAP_FILE" ]; then
    echo "FEHLER: Karte $MAP_FILE nicht gefunden. Vorhanden:" $(cd "$REPO_DIR/map" && ls *.yaml)
    exit 1
fi
echo ">>> Karte: $MAP_FILE"

CONTROL="${CONTROL:-1}"
INITIAL_MODE="${INITIAL_MODE:-idle}"
UWB_FOLLOW_MODE="${UWB_FOLLOW_MODE:-navigate}"

# ROS-Umgebung laden
if [ -n "$1" ]; then
    ROS_DISTRO="$1"
elif [ -z "$ROS_DISTRO" ]; then
    ROS_DISTRO="$(ls /opt/ros 2>/dev/null | head -n 1)"
fi

if [ -z "$ROS_DISTRO" ] || [ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    echo "FEHLER: Keine ROS2-Installation unter /opt/ros gefunden."
    exit 1
fi
echo ">>> ROS-Distro: $ROS_DISTRO"

source "/opt/ros/$ROS_DISTRO/setup.bash"

source "$WS/install/setup.bash"

# Beim Beenden (Strg+C oder systemctl stop) alle Launches sauber mitbeenden
# (der mode_manager beendet dabei auch ein laufendes uwb.launch.py)
trap "kill -INT 0" SIGINT SIGTERM

ros2 launch rplidar_ros rplidar.launch.py &
sleep 3

ros2 launch hoverboard_demo_bringup hoverboard.launch.py &
sleep 5

#ros2 launch slam_toolbox online_async_launch.py \
#    use_sim_time:=false \
#    slam_params_file:="$CONFIG/mapper_params_online_async.yaml" &
sleep 5

ros2 launch controller_package nav2.launch.py \
  params_file:="$NAV2_PARAMS" \
  map:="$MAP_FILE" &

# Fernsteuerung: mode_manager (Moduswechsel), loop_node (wartet auf "start"),
# config_server (Einstellungen aus dem Web-Leitstand, schreibt nach config/)
if [ "$CONTROL" = "1" ]; then
    sleep 5
    ros2 launch controller_package rover_control.launch.py \
      config_dir:="$CONFIG" \
      nav2_params_file:="$NAV2_PARAMS" \
      points_file:="$CONFIG/loop_points.yaml" \
      initial_mode:="$INITIAL_MODE" \
      uwb_follow_mode:="$UWB_FOLLOW_MODE" &
fi

wait
