#!/bin/bash
# Starts the web demo; with SIM=1 also the simulated rover; with ROVER_HOST the
# zenoh bridge that fetches the topics from the rover (container on a PC).
set -e
source /opt/ros/jazzy/setup.bash

if [ "$SIM" = "1" ]; then
    echo ">>> Simulation: simulierter Rover wird gestartet"
    python3 /app/fake_rover.py &
    # Einstellungen: echter config_server aus dem Repo (docker-compose.sim.yml bindet ihn ein),
    # auf einer Kopie der Config, damit die Simulation keine Dateien im Repo ändert
    if [ -f /shoprover/config_server.py ] && [ -d /shoprover/config ]; then
        rm -rf /tmp/config && cp -r /shoprover/config /tmp/config
        python3 /shoprover/config_server.py --ros-args -p config_dir:=/tmp/config &
    fi
elif [ -n "$ROVER_HOST" ]; then
    echo ">>> Verbinde mit dem Rover über Zenoh: tcp/${ROVER_HOST}:${ROVER_PORT:-7447}"
    # the bridge exits when the rover is not reachable (yet): try again until it is
    (
        while true; do
            RUST_LOG="${ZENOH_LOG:-error}" zenoh-bridge-ros2dds client \
                -e "tcp/${ROVER_HOST}:${ROVER_PORT:-7447}" --no-multicast-scouting || true
            echo ">>> Rover ${ROVER_HOST}:${ROVER_PORT:-7447} nicht erreichbar, neuer Versuch in 3 s" \
                 "(läuft auf dem Pi start.sh bzw. zenoh-bridge-ros2dds?)"
            sleep 3
        done
    ) &
fi

echo ">>> Web-Demo auf Port ${WEB_PORT}"
exec python3 /app/web_bridge.py
