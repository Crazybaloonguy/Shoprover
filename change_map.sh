#!/bin/bash
#
# Wechselt die Karte des laufenden Shoprovers (Nav2 map_server), ohne start.sh neu zu starten.
#
#   ./change_map.sh              # vorhandene Karten anzeigen
#   ./change_map.sh shoprover    # map/shoprover.yaml laden
#   ./change_map.sh /pfad/zu/karte.yaml
#
# Danach die Startpose neu setzen (Web-Leitstand "Startpose" oder RViz "2D Pose Estimate"),
# sonst sucht AMCL den Rover an der alten Stelle. Loop-Checkpoints (config/loop_points.yaml)
# gehören zu einer Karte: nach dem Wechsel neu setzen.
# Für den nächsten Start dieselbe Karte: MAP=<name> ./start.sh

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -z "$1" ]; then
    echo "Karten in $REPO_DIR/map:"
    (cd "$REPO_DIR/map" && ls *.yaml | sed 's/\.yaml$//; s/^/  /')
    echo "Aufruf: $0 <name>"
    exit 0
fi

case "$1" in
    /*)      MAP_FILE="$1" ;;
    *.yaml)  MAP_FILE="$REPO_DIR/map/$1" ;;
    *)       MAP_FILE="$REPO_DIR/map/$1.yaml" ;;
esac
if [ ! -f "$MAP_FILE" ]; then
    echo "FEHLER: Karte $MAP_FILE nicht gefunden."
    exit 1
fi

if [ -z "$ROS_DISTRO" ]; then
    ROS_DISTRO="$(ls /opt/ros 2>/dev/null | head -n 1)"
fi
source "/opt/ros/$ROS_DISTRO/setup.bash"

echo ">>> Lade Karte $MAP_FILE"
OUT="$(ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: '$MAP_FILE'}" 2>&1)"
echo "$OUT" | tail -n 3
# LoadMap.result: 0 = RESULT_SUCCESS
if echo "$OUT" | grep -q "result=0"; then
    echo ">>> Karte geladen. Jetzt die Startpose neu setzen."
else
    echo "FEHLER: Karte nicht geladen (läuft start.sh bzw. Nav2?)."
    exit 1
fi
