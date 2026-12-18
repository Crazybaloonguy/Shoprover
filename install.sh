#!/bin/bash
# Installiert alle Abhängigkeiten und baut den ROS2-Workspace.
# Aufruf: ./install.sh            (ROS-Distro wird automatisch erkannt)
#         ./install.sh jazzy      (Distro explizit angeben)

set -e  # bei Fehler abbrechen

cd "$(dirname "$0")"   # in den Repo-Ordner wechseln

# --- ROS-Distro bestimmen ---------------------------------------------------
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

# --- Submodule holen --------------------------------------------------------
echo ">>> Submodule aktualisieren"
git submodule update --init --recursive

# --- Pakete installieren ----------------------------------------------------
echo ">>> apt-Pakete installieren"
sudo apt update
sudo apt install -y \
    ros-dev-tools \
    ros-$ROS_DISTRO-navigation2 \
    ros-$ROS_DISTRO-nav2-bringup \
    ros-$ROS_DISTRO-slam-toolbox \
    ros-$ROS_DISTRO-xacro

# --- Zenoh-Bridge für den Web-Leitstand auf dem PC ----------------------------
# Version muss zu ZENOH_VERSION in DockerDemoRover/Dockerfile passen.
ZENOH_VERSION=1.9.0
echo ">>> zenoh-bridge-ros2dds $ZENOH_VERSION installieren"
echo "deb [trusted=yes] https://download.eclipse.org/zenoh/debian-repo/ /" \
    | sudo tee /etc/apt/sources.list.d/zenoh.list >/dev/null
sudo apt update
sudo apt install -y --allow-downgrades "zenoh-bridge-ros2dds=$ZENOH_VERSION"
sudo apt-mark hold zenoh-bridge-ros2dds   # kein Update auf eine andere Version als im Container

# Als eigener Dienst: läuft ab dem Booten, unabhängig von start.sh. Konfiguration
# direkt aus dem Repo (config/zenoh_bridge_pi.json5), als dieser Benutzer.
echo ">>> zenoh-bridge-ros2dds als Dienst einrichten"
sudo mkdir -p /etc/systemd/system/zenoh-bridge-ros2dds.service.d
sudo tee /etc/systemd/system/zenoh-bridge-ros2dds.service.d/shoprover.conf >/dev/null <<EOT
[Service]
User=$USER
Environment=ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
Environment=RUST_LOG=warn
ExecStart=
ExecStart=/usr/bin/zenoh-bridge-ros2dds -c $(pwd)/config/zenoh_bridge_pi.json5
EOT
sudo systemctl daemon-reload
sudo systemctl enable --now zenoh-bridge-ros2dds
sudo systemctl restart zenoh-bridge-ros2dds

# --- rosdep -----------------------------------------------------------------
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    echo ">>> rosdep initialisieren"
    sudo rosdep init
fi
rosdep update

echo ">>> Abhängigkeiten per rosdep installieren"
cd ros2_ws
rosdep install --from-paths src -y --ignore-src --rosdistro "$ROS_DISTRO"

# --- Bauen ------------------------------------------------------------------
echo ">>> Workspace bauen"
colcon build --symlink-install

echo ""
echo ">>> Fertig! Starten mit: ./start.sh"