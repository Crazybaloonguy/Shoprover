# Shoprover – Bau-, Flash- und Installationsanleitung (Build Guide)

Diese Anleitung beschreibt detailliert die Einrichtung, den Build-Prozess und das Flashen aller Software- und Firmware-Komponenten des Shoprovers. Sie richtet sich an Nachfolgegruppen und alle, die das System nachbauen oder weiterentwickeln möchten.

> Stand: 17.12.2026 (Code-Stand `bca1d33`). Die Details zum UWB-Paket stehen in [`ros2_ws/src/uwb_package/README.md`](../ros2_ws/src/uwb_package/README.md), die zum Tag in [`UWB/Driver/pico_pi/README.md`](../UWB/Driver/pico_pi/README.md).

---

## Inhaltsverzeichnis

1. [Systemübersicht der Software-Komponenten](#1-systemübersicht-der-software-komponenten)
2. [Hoverboard-Firmware (FOC)](#2-hoverboard-firmware-foc)
   - [Herkunft](#21-herkunft)
   - [Was wurde konfiguriert?](#22-was-wurde-konfiguriert)
   - [Hardware & Flashing-Werkzeuge](#23-hardware--flashing-werkzeuge)
   - [Sicherheitshinweise](#24-sicherheitshinweise)
   - [Schritt-für-Schritt: Entsperren & Flashen](#25-schritt-für-schritt-entsperren--flashen)
   - [Verdrahtung für die UART-Steuerung](#26-verdrahtung-für-die-uart-steuerung)
3. [Raspberry Pi & ROS 2 Workspace (`ros2_ws`)](#3-raspberry-pi--ros-2-workspace-ros2_ws)
   - [Voraussetzungen & Systempakete](#31-voraussetzungen--systempakete)
   - [Workspace bauen (`install.sh` / `colcon build`)](#32-workspace-bauen-installsh--colcon-build)
   - [ROS 2 Packages im Überblick](#33-ros-2-packages-im-überblick)
   - [Starten (`start.sh`, UWB, Loop)](#34-starten-startsh-uwb-loop)
4. [UWB-Tracking-System (Qorvo DWM3000EVB)](#4-uwb-tracking-system-qorvo-dwm3000evb)
   - [Tag-Seite: Raspberry Pi Pico 2 W](#41-tag-seite-raspberry-pi-pico-2-w)
   - [Rover-Seite: Raspberry Pi 4 mit 3 Ankern](#42-rover-seite-raspberry-pi-4-mit-3-ankern)
5. [Inbetriebnahme-Checkliste (Bring-Up Guide)](#5-inbetriebnahme-checkliste-bring-up-guide)
6. [Troubleshooting & FAQ](#6-troubleshooting--faq)

---

## 1. Systemübersicht der Software-Komponenten

Der Shoprover besteht aus drei miteinander kommunizierenden Recheneinheiten:

```mermaid
flowchart TD
    subgraph Rover ["Shoprover (Fahrzeug)"]
        subgraph RPi ["Raspberry Pi 4 (Ubuntu 24.04 + ROS 2 Jazzy)"]
            LIDAR_NODE["rplidar_ros"]
            UWB_NODE["uwb_package: uwb_node<br/>(+ Ranging-Prozess, SPI)"]
            TELEOP["joy_node + teleop_twist_joy"]

            subgraph HB_CTRL ["hoverboard_ros2_control"]
                RSP["robot_state_publisher (URDF)"]
                R2C["ros2_control_node + diff_drive_controller"]
            end

            LOC["map_server + AMCL<br/>(Karte map/semcon.yaml)"]

            subgraph NAV2 ["Nav2 (controller_package/launch/nav2.launch.py)"]
                BT["bt_navigator (follow_tag.xml)"]
                PLANNER["planner_server + global_costmap"]
                CONTROLLER["controller_server (MPPI) + local_costmap"]
                SMOOTH["velocity_smoother + collision_monitor"]
                BT --> PLANNER --> CONTROLLER --> SMOOTH
            end
            FOLLOW["Following Server<br/>(optional, follow_mode)"]
        end

        subgraph Mainboard ["Hoverboard Mainboard (STM32F103)"]
            FOC["hoverboard-firmware-hack-FOC (VARIANT_USART)"]
            M1["Linker Motor"]
            M2["Rechter Motor"]
        end

        LIDAR_HW["RPLIDAR (USB)"] --> LIDAR_NODE
        UWB_REC["3x UWB-Anker (SPI)"] --> UWB_NODE
        PS4["PS4-Controller"] --> TELEOP

        LIDAR_NODE -- "/scan" --> LOC
        LIDAR_NODE -- "/scan" --> NAV2
        R2C -- "TF odom → base_link" --> LOC
        RSP -- "TF base_link → laser" --> LOC
        LOC -- "/map + TF map → odom" --> NAV2
        R2C -- "/hoverboard_base_controller/odom" --> UWB_NODE

        UWB_NODE -- "NavigateToPose + /goal_update<br/>(Ziel vor der Person)" --> BT
        UWB_NODE -. "/uwb/tag_pose" .-> FOLLOW
        FOLLOW -. "cmd_vel_nav" .-> SMOOTH
        SMOOTH -- "/cmd_vel (TwistStamped)" --> R2C
        TELEOP -- "/cmd_vel (TwistStamped)" --> R2C

        R2C -- "UART /dev/ttyS0 (115200 Baud)" --> FOC
        FOC --> M1
        FOC --> M2
    end

    subgraph PC ["Laptop / PC"]
        RVIZ["RViz (2D Pose Estimate)"]
    end

    RVIZ -. "/initialpose (WLAN)" .-> LOC
    LOC -. "/map" .-> RVIZ

    subgraph Person ["Person (Getragener UWB-Tag)"]
        PICO["Raspberry Pi Pico 2 W (MicroPython)"]
        UWB_TAG["1x UWB-Tag (DWM3000EVB)"]
        PICO --> UWB_TAG
    end

    UWB_TAG -. "UWB Funk (DS-TWR)" .-> UWB_REC

```

Die Karte wird einmalig mit `slam_toolbox` (`config/mapper_params_online_async.yaml`) aufgenommen; im Betrieb lokalisiert AMCL den Rover darin. In `config/` liegen außerdem Versuchskonfigurationen mit dem MPPI-Controller (`nav2_mppi.yaml`) und dem SmacPlannerLattice (`nav2_lattice.yaml`).

| Komponente | Verzeichnis im Repository | Ziel-Hardware | Funktion |
|---|---|---|---|
| **Hoverboard-Firmware** | [`hoverboard-firmware-hack-FOC/`](../hoverboard-firmware-hack-FOC/) | STM32F103 Mainboard | Field-Oriented Control (FOC) Motorsteuerung, UART-Empfang |
| **ROS 2 Workspace** | [`ros2_ws/`](../ros2_ws/) | Raspberry Pi 4 | LiDAR, Lokalisierung, Navigation, Antrieb, UWB |
| **Hoverboard-Treiber (Submodul)** | [`ros2_ws/src/hoverboard_ros2_control/`](https://github.com/mkraft3/hoverboard_ros2_control) | Raspberry Pi 4 | ros2_control-Hardware-Interface, URDF, Bringup |
| **UWB-Anker** | [`ros2_ws/src/uwb_package/`](../ros2_ws/src/uwb_package/) | Raspberry Pi 4 | SPI-Ansteuerung der 3 UWB-Anker, Positionsberechnung, Ziele für Nav2 |
| **UWB Pico-Treiber** | [`UWB/Driver/pico_pi/`](../UWB/Driver/pico_pi/) | Raspberry Pi Pico 2 W | UWB-Tag der zu folgenden Person |
| Konfiguration & Karten | [`config/`](../config/), [`map/`](../map/) | Raspberry Pi 4 | Nav2-, SLAM- und Joystick-Parameter, Karten |

---

## 2. Hoverboard-Firmware (FOC)

### 2.1 Herkunft

Die Firmware im Verzeichnis `hoverboard-firmware-hack-FOC/` basiert auf dem Repository [EFeru/hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC). Sie steuert die BLDC-Motoren des Hoverboard-Mainboards (STM32F103) über Field Oriented Control (FOC).

### 2.2 Was wurde konfiguriert?

Folgende Konfigurationen wurden für den Shoprover in der Firmware vorgenommen:

1. **Aktivierung der seriellen Steuerung (`VARIANT_USART`)**:
   - In [`hoverboard-firmware-hack-FOC/Inc/config.h`](../hoverboard-firmware-hack-FOC/Inc/config.h):
     ```c
     #define VARIANT_USART  // Steuerung über serielles Protokoll via UART
     ```
   - In [`hoverboard-firmware-hack-FOC/platformio.ini`](../hoverboard-firmware-hack-FOC/platformio.ini):
     ```ini
     default_envs = VARIANT_USART
     ```

2. **UART-Schnittstelle & Baudrate**:
   - Das Board empfängt Befehle über **USART2** (Kabel der linken Sensorplatine) mit **115200 Baud**, 8 Datenbits, kein Paritätsbit, 1 Stoppbit (8N1).
   - `FEEDBACK_SERIAL_USART2` ist aktiv: Das Board sendet zyklisch Telemetriedaten (gemessene Rad-Drehzahlen, Batteriespannung, Temperatur) an den Rechner zurück.

3. **Regelungsmodus (FOC)**:
   - `CTRL_TYP_SEL = FOC_CTRL` (Field Oriented Control aktiv).
   - `CTRL_MOD_REQ = SPD_MODE` (Drehzahlregelung; bis 07.12.2026 `VLT_MODE`).
   - Maximaler Phasenstrom: `I_MOT_MAX = 15` A, maximale Drehzahl `N_MOT_MAX = 1000` rpm.

4. **Timeouts**:
   - `SERIAL_TIMEOUT = 160` (≈ 0,8 s): Bleiben gültige UART-Befehle aus, schaltet die Firmware die Motoren ab. Diese Sicherheitsfunktion ist aktiv.
   - `INACTIVITY_TIMEOUT = 0`: Das automatische Abschalten nach 8 Minuten Stillstand ist deaktiviert (in `Src/main.c` per `#if INACTIVITY_TIMEOUT > 0` abgesichert), damit der Rover beim Warten nicht ausgeht.

5. **Serielles Datenprotokoll**:
   - Startframe: `0xABCD` (2 Bytes, Little-Endian: `0xCD 0xAB`).
   - Befehlspaket (8 Bytes):
     - `Start Frame`: `0xABCD` (uint16)
     - `Steer`: Lenkung von `-1000` (voll links) bis `+1000` (voll rechts) (int16)
     - `Speed`: Geschwindigkeit von `-1000` (voll rückwärts) bis `+1000` (voll vorwärts) (int16)
     - `Checksum`: `Start ^ Steer ^ Speed` (XOR der drei 16-Bit-Werte, uint16)
   - Im Betrieb spricht das C++-Hardware-Interface `hoverboard_hardware_interface` (Submodul `hoverboard_ros2_control`) dieses Protokoll. Die Python-Bibliothek [`motor_package/libs/hover_serial.py`](../ros2_ws/src/motor_package/libs/hover_serial.py) implementiert es ebenfalls und eignet sich für einfache Tests.

### 2.3 Hardware & Flashing-Werkzeuge

- **Programmiergerät**: ST-Link V2 (USB-Dongle) oder kompatibler SWD-Programmierer.
- **Kabel**: 4x Dupont-Kabel (weiblich-weiblich oder Buchse auf Stiftleiste/Klemmen).
- **Software**:
  - Entweder **PlatformIO** (VS Code Erweiterung oder CLI: `pip install platformio`)
  - Oder **GNU Arm Embedded Toolchain** (`gcc-arm-none-eabi`) + **stlink-tools** (`st-flash`) bzw. **OpenOCD**.

### 2.4 Sicherheitshinweise

> [!WARNING] Hinweise zur Spannungsversorgung und Mechanik
> 1. **3,3V-Versorgung beim Flashen**:
>    Wird das Mainboard über die Batterie versorgt, darf der 3,3V-Pin des ST-Link **nicht** verbunden werden (nur GND, SWDIO und SWCLK anschließen). Wird ohne Akku geflasht, erfolgt die Versorgung über den 3,3V-Pin des ST-Link; hierbei muss gegebenenfalls der Ein-/Ausschalter des Boards gedrückt oder überbrückt werden, damit der Mikrocontroller bestromt bleibt.
> 2. **Räder aufbocken**:
>    Beim Flashen und bei Funktionstests muss das Chassis aufgebockt sein, sodass sich die Räder frei drehen können.

### 2.5 Schritt-für-Schritt: Entsperren & Flashen

#### 1. SWD-Schnittstelle am Hoverboard-Mainboard lokalisieren
Auf dem Mainboard (nahe dem STM32F103-Chip) befindet sich eine 4-Pin-Leiste oder Lötpunkte:
- **GND**
- **SWCLK**
- **SWDIO**
- **3.3V** (nur bei abgeklemmtem Akku verwenden)

Verbinden Sie die Pins 1:1 mit den entsprechenden Pins des ST-Link V2.

#### 2. Schreib-/Ausleseschutz entsperren (Readout Protection Unlock)
Viele originale Hoverboards sind ab Werk schreib- und lesegeschützt. Vor dem ersten Flashen muss der Chip entsperrt werden.

**Option A: Über OpenOCD / Makefile (Linux)**
```bash
cd hoverboard-firmware-hack-FOC
make unlock
```
*(Dies führt `openocd -f interface/stlink-v2.cfg -f target/stm32f1x.cfg -c init -c "reset halt" -c "stm32f1x unlock 0"` aus).*

**Option B: Über STM32CubeProgrammer / ST-Link Utility (Windows/GUI)**
1. ST-Link Utility oder STM32CubeProgrammer öffnen und **Connect** klicken.
2. Zu **Target -> Option Bytes** (bzw. **OB**) navigieren.
3. Den **Read Out Protection (ROP)** auf Level 0 (Disabled) setzen und mit **Apply** bestätigen. Der Chip führt dabei einen Massen-Erase durch.

#### 3. Firmware kompilieren und flashen

**Methode A: Mit PlatformIO (Empfohlen)**
```bash
cd hoverboard-firmware-hack-FOC

# Nur kompilieren:
pio run -e VARIANT_USART

# Kompilieren und via ST-Link flashen:
pio run -e VARIANT_USART -t upload
```

**Methode B: Mit Make & arm-none-eabi-gcc**
```bash
# Toolchain installieren (Debian/Ubuntu):
sudo apt install gcc-arm-none-eabi stlink-tools

cd hoverboard-firmware-hack-FOC

# Kompilieren:
make VARIANT=VARIANT_USART

# Flashen über st-flash:
make flash
# bzw. direkt:
st-flash --reset write build/hover.bin 0x8000000
```

### 2.6 Verdrahtung für die UART-Steuerung

Das Hoverboard wird über das 4-polige Kabel der **linken Sensorplatine** (USART2) mit dem Raspberry Pi (oder USB-zu-UART-Adapter) verbunden:

| Pin Sensor-Kabel | Signal | Anschluss Raspberry Pi / USB-UART | Hinweis |
|---|---|---|---|
| **Pin 1 (Schwarz)** | GND | GND | Gemeinsame Masse zwingend erforderlich |
| **Pin 2 (Rot)** | 12V / 15V | Nicht verbinden | Zu hohe Spannung für Logikbausteine |
| **Pin 3 (Grün/Gelb)** | USART2 TX | RX (z. B. Pi GPIO15 / USB-UART RX) | Hoverboard Telemetrie-Ausgang (3,3V) |
| **Pin 4 (Blau/Weiß)** | USART2 RX | TX (z. B. Pi GPIO14 / USB-UART TX) | Hoverboard Steuerungs-Eingang (3,3V) |

Die serielle Schnittstelle, die ros2_control öffnet, steht im URDF des Submoduls: `hoverboard_demo_description/urdf/ros2_control.xacro`, Parameter `device` (Standard `/dev/ttyS0` = GPIO14/15) und `baud_rate` (`115200`). Bei einem USB-UART-Adapter dort z. B. `/dev/ttyUSB0` eintragen und neu bauen.

> [!WARNING] Spannungspegel
> - **USART2 (Kabel linke Seite)**: Arbeitet mit 3,3V-Logikpegel (nicht 5V-tolerant) und ist direkt mit den GPIOs des Raspberry Pi kompatibel.
> - Der 12V/15V-Pin des Sensorkabels darf nicht mit dem Raspberry Pi oder Mikrocontrollern verbunden werden.

---

## 3. Raspberry Pi & ROS 2 Workspace (`ros2_ws`)

### 3.1 Voraussetzungen & Systempakete

Auf dem Raspberry Pi 4 wird **Ubuntu 24.04.5 LTS** und **ROS 2 Jazzy Jalisco** verwendet (Installation: [docs/RaspberryPi.md](RaspberryPi.md)).

1. **Systempakete und ROS 2 Build-Tools installieren**:
   ```bash
   sudo apt update
   sudo apt install -y \
       python3-colcon-common-extensions \
       python3-rosdep \
       python3-serial \
       python3-spidev \
       python3-lgpio \
       git build-essential
   ```
   Nav2, SLAM Toolbox und xacro installiert `install.sh` (siehe 3.2).

2. **Benutzerrechte für serielle Schnittstellen vergeben**:
   ```bash
   sudo usermod -a -G dialout $USER
   ```
   *Danach einmal ab- und wieder anmelden, damit die Gruppenänderung aktiv wird.*

3. **udev-Regeln für RPLIDAR einrichten (optional, aber empfohlen)**:
   ```bash
   cd ~/Shoprover/ros2_ws/src/rplidar_ros/scripts
   chmod +x create_udev_rules.sh
   sudo ./create_udev_rules.sh
   ```
   *Erstellt den dauerhaften Gerätenamen `/dev/rplidar` mit passenden Leserechten.*

4. **Für die UWB-Anker**: SPI, GPIO-Rechte und Echtzeitpriorität einrichten, siehe [4.2](#42-rover-seite-raspberry-pi-4-mit-3-ankern).

### 3.2 Workspace bauen (`install.sh` / `colcon build`)

Das Repository enthält das Submodul `hoverboard_ros2_control`, deshalb mit `--recursive` klonen:

```bash
git clone --recursive https://github.com/Crazybaloonguy/Shoprover.git ~/Shoprover
cd ~/Shoprover
./install.sh            # ROS-Distro wird automatisch erkannt
# oder: ./install.sh jazzy
```

`install.sh` aktualisiert die Submodule, installiert `ros-dev-tools`, `navigation2`, `nav2-bringup`, `slam-toolbox` und `xacro`, initialisiert `rosdep`, installiert alle Abhängigkeiten der Pakete und baut den Workspace mit `colcon build --symlink-install`.

Manuell (z. B. nach Änderungen an einem Paket):

```bash
cd ~/Shoprover
git submodule update --init --recursive   # nach jedem git pull
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

> [!TIP] Autoload in der `.bashrc`
> Um den Workspace automatisch bei jedem Terminal-Start verfügbar zu haben:
> ```bash
> echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
> echo "source ~/Shoprover/ros2_ws/install/setup.bash" >> ~/.bashrc
> ```

### 3.3 ROS 2 Packages im Überblick

- **[`hoverboard_ros2_control`](https://github.com/mkraft3/hoverboard_ros2_control)** (Git-Submodul):
  - `hoverboard_hardware_interface`: ros2_control-Hardware-Interface, spricht das serielle Protokoll der Firmware.
  - `hoverboard_demo_description`: URDF/Xacro des Rovers (inkl. LiDAR-Link `laser`), RViz-Konfigurationen.
  - `hoverboard_demo_bringup`: `hoverboard.launch.py` startet `ros2_control_node` mit `diff_drive_controller` (`/hoverboard_base_controller`), `robot_state_publisher`, `joy_node` und `teleop_twist_joy` (PS4-Controller). Parameter: `config/hoverboard_controllers.yaml` (Radabstand, Radradius, `cmd_vel_timeout`).
- **[`uwb_package`](../ros2_ws/src/uwb_package/)**:
  - `uwb_node`: initialisiert die 3 DW3000-Anker, Handshake mit dem Tag, Positionsberechnung (Hampel-Filter, Least Squares, Kalman-Filter) und Ziele für Nav2 (`NavigateToPose` mit `behavior_trees/follow_tag.xml`, `/goal_update`) bzw. den Following Server (`/uwb/tag_pose`).
  - `launch/uwb.launch.py`: Ankeradressen, -positionen und -offsets, `follow_mode` (`navigate`, `following`, `hybrid`).
  - Ausführlich: [uwb_package/README.md](../ros2_ws/src/uwb_package/README.md).
- **[`controller_package`](../ros2_ws/src/controller_package/)**:
  - `launch/nav2.launch.py`: startet nur die benötigten Nav2-Server (map_server, AMCL, controller, planner, behavior, bt_navigator, velocity_smoother, collision_monitor), standardmäßig in einem Container. Parameter `params_file` und `map` sind Pflicht.
  - `loop_node.py` + `launch/loop.launch.py`: Loop-Modus, fährt die Checkpoints aus `config/loop_points.yaml` immer wieder ab (siehe 3.4).
  - `controller_node.py`: früher Prototyp der Hinderniserkennung (Abstand < 0,5 m im 60°-Frontbereich), wird im Betrieb nicht gestartet.
- **[`rplidar_ros`](../ros2_ws/src/rplidar_ros/)**:
  - ROS 2 Treiber für den RPLIDAR-Sensor (Standard-Topic: `/scan`).
- **[`motor_package`](../ros2_ws/src/motor_package/)** (Prototyp, durch `hoverboard_ros2_control` ersetzt):
  - `libs/hover_serial.py`: Python-Klasse für das serielle Hoverboard-Protokoll, nützlich für Tests ohne ROS.

### 3.4 Starten (`start.sh`, UWB, Loop)

Kurzanleitung für den Betrieb (Pi starten, Leitstand am PC, Karte wechseln mit `MAP=` bzw. `./change_map.sh`): [Start_Rover.md](Start_Rover.md).

#### 1. Antrieb, LiDAR und Navigation
```bash
# Terminal 1:
cd ~/Shoprover
./start.sh
```
`start.sh` startet nacheinander:
1. `ros2 launch rplidar_ros rplidar.launch.py`
2. `ros2 launch hoverboard_demo_bringup hoverboard.launch.py`
3. `ros2 launch controller_package nav2.launch.py params_file:=config/nav2_mppi.yaml map:=map/semcon.yaml` (Karte mit `MAP=<name>`) (MPPI-Controller; mit `NAV2=rpp ./start.sh` stattdessen Regulated Pure Pursuit aus `config/nav2_amcl_new.yaml`)
4. `ros2 launch controller_package rover_control.launch.py` – `mode_manager` (Moduswechsel), `loop_node` (wartet auf „start“) und `config_server` (Einstellungen aus dem Web-Leitstand)

Die **Zenoh-Bridge** für den Web-Leitstand läuft getrennt davon als systemd-Dienst (von `install.sh` eingerichtet, `config/zenoh_bridge_pi.json5`, Port 7447). Prüfen mit `systemctl status zenoh-bridge-ros2dds`.

Mit `Strg+C` werden alle Launches gemeinsam beendet (der Rover hält an).

**Web-Leitstand auf dem PC** (Windows/Linux/macOS mit Docker, im selben WLAN wie der Pi):
```powershell
cd Shoprover\DockerDemoRover
$env:ROVER_HOST="<IP des Pi>"      # gibt start.sh beim Start aus
docker compose -f docker-compose.pc.yml up -d --build
# http://localhost:8080
```
Danach die Startpose setzen: im Web-Leitstand mit **⌖ Startpose** oder in RViz mit **2D Pose Estimate**.

Optionen (Umgebungsvariablen):

| Variable | Standard | Bedeutung |
|---|---|---|
| `CONTROL` | `1` | `0` = ohne `mode_manager`/`loop_node`/`config_server`, UWB und Loop dann von Hand starten (Abschnitte 2 und 3) |
| `INITIAL_MODE` | `idle` | Modus nach dem Start: `idle`, `manual`, `loop`, `uwb` |
| `UWB_FOLLOW_MODE` | `navigate` | `navigate`, `hybrid` oder `following` |

```bash
INITIAL_MODE=uwb ./start.sh               # gleich der Person folgen
```

Fahr-, UWB- und Loop-Parameter stellt man im Web-Leitstand unter **⚙ Einstellungen** ein (live, auf Wunsch in `config/nav2_mppi.yaml` bzw. `config/rover_params.yaml` gespeichert). Den Modus (Stopp, Manuell, UWB folgen, Loop) wechselt man im Web-Leitstand oder mit `ros2 topic pub --once /rover/set_mode std_msgs/String "data: loop"`. Details: [DockerDemoRover/README.md](../DockerDemoRover/README.md).

#### 2. Personenverfolgung
Mit `start.sh` (Standard): Tag (Pico) einschalten, im Web-Leitstand **UWB folgen** wählen. Von Hand (nur mit `CONTROL=0`, sonst starten zwei Modi gleichzeitig):
```bash
# Terminal 2:
source ~/Shoprover/ros2_ws/install/setup.bash
ros2 launch uwb_package uwb.launch.py                      # Nav2 NavigateToPose
# oder: ros2 launch uwb_package uwb.launch.py follow_mode:=hybrid
# Distanzen und Position jeder Runde: ... log_level:=debug
```

#### 3. Loop (Checkpoints immer wieder abfahren)
Statt der Personenverfolgung (**nicht gleichzeitig**: beide schicken `NavigateToPose`). Nav2 läuft (`start.sh`) und die Startpose ist gesetzt.

Mit `start.sh` (Standard): im Web-Leitstand **Punkte setzen** (auf den Boden klicken), **An Rover senden**, **Loop starten**. Von Hand (nur mit `CONTROL=0`):

```bash
# Terminal 2: Checkpoints platzieren – in RViz mit "Publish Point" auf die Karte klicken
ros2 launch controller_package loop.launch.py record:=true clear:=true
# Strg+C, dann den Loop fahren (endlos):
ros2 launch controller_package loop.launch.py
# Varianten: laps:=3   start_index:=2   points_file:=/pfad/datei.yaml
```

- Jeder Klick wird sofort in `config/loop_points.yaml` gespeichert (Punkte `P1`, `P2`, …). Dort lassen sich Namen, Ausrichtung `yaw` (rad) und Wartezeit `wait` (s) pro Punkt nachtragen. Ohne `yaw` schaut der Rover zum nächsten Punkt.
- Schlägt ein Punkt fehl (blockiert), wird er nach `retry_delay` (3 s) erneut versucht, nach `max_retries` (2) übersprungen.
- `Strg+C` bricht die laufende Navigation ab, der Rover bleibt stehen.
- Status: `ros2 topic echo /loop/status`. In RViz `/loop/checkpoints` (PoseArray) anzeigen. Die Web-Demo zeigt die Punkte nummeriert auf der Karte.

#### Nur fahren (ohne Navigation)
```bash
ros2 launch hoverboard_demo_bringup hoverboard.launch.py   # Fahren mit dem PS4-Controller
```

#### Neue Karte aufnehmen
```bash
ros2 launch rplidar_ros rplidar.launch.py
ros2 launch hoverboard_demo_bringup hoverboard.launch.py
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
    slam_params_file:=$HOME/Shoprover/config/mapper_params_online_async.yaml
```
Mit dem Controller durch den Raum fahren und die Karte (z. B. über das SLAM-Toolbox-Panel in RViz) unter `map/` speichern. In `start.sh` den Pfad bei `map:=` anpassen.

---

## 4. UWB-Tracking-System (Qorvo DWM3000EVB)

Zur Verfolgung der Person kommt Ultra-Wideband (UWB) mit **Qorvo DWM3000EVB** Modulen zum Einsatz: 1 Tag bei der Person, 3 Anker am Rover. Der Tag misst reihum per Double-Sided Two-Way Ranging den Abstand zu jedem Anker.

### 4.1 Tag-Seite: Raspberry Pi Pico 2 W

Die Person trägt den mobilen Tag bestehend aus einem **Raspberry Pi Pico 2 W** und einem **DWM3000EVB**.

#### 1. MicroPython flashen
1. **BOOTSEL**-Taste auf dem Pico gedrückt halten und den Pico per USB an den PC anschließen.
2. In [Thonny](https://thonny.org) rechts unten auf den Interpreter klicken -> **Configure interpreter... -> MicroPython (Raspberry Pi Pico)**.
3. **Install or update MicroPython** auswählen und für **Raspberry Pi Pico 2 W** installieren.

#### 2. Hardware-Verkabelung Pico 2 W mit DWM3000EVB
| DWM3000EVB Pin | Pico 2 W Pin | GPIO-Funktion |
|---|---|---|
| SPI CLK | Pin 24 | GP18 |
| SPI MISO | Pin 21 | GP16 |
| SPI MOSI | Pin 25 | GP19 |
| SPI CSn | Pin 22 | GP17 |
| 3V3 | Pin 36 | 3V3 OUT |
| GND | Pin 23 | GND |
| RSTn | Pin 12 | GP9 (bei Flexypin) oder GP7 (Pin 10 bei ArduPico) |
| IRQ (optional) | Pin 4 | GP2 |

Das verwendete Board in `dw_platform/port.py` einstellen (`BOARD = "flexypin"` oder `"ardupico"`).

> [!IMPORTANT]
> **Jumper J1 auf dem DWM3000EVB auf „Up“** stecken, damit das Modul mit den 3,3 V des Pico versorgt wird.

#### 3. Treiber und Tag-Programm auf den Pico übertragen
Die folgenden Ordner und Dateien aus [`UWB/Driver/pico_pi/`](../UWB/Driver/pico_pi/) müssen über Thonny (Ansicht -> Dateien) in das Stammverzeichnis `/` des Pico kopiert werden:
- `decadriver/`
- `dw_platform/` (hieß früher `platform/`; ein alter `platform/`-Ordner auf dem Pico kann gelöscht werden)
- `shared_data/`
- `config_options.py`
- `commmunication_utils.py`
- `handshake.py`
- `ranging.py`
- `main.py` (das Tag-Programm, startet beim Einstecken automatisch)

Nach Änderungen am Treiber die geänderten Dateien erneut hochladen.

#### 4. Tag starten
Pico einstecken (oder `main.py` in Thonny mit **F5** starten). Der Tag wartet, bis sich 3 Anker registriert haben, und misst danach reihum. **Den Tag immer vor den Ankern starten.**

Testbeispiele ohne Anker (in Thonny öffnen und mit **F5** starten): `examples/ex_00a_read_dev_id/main.py`, `ex_01a_simple_tx`, `ex_02a_simple_rx`, `ex_05a_ds_twr_initiator`, `ex_05b_ds_twr_responder`. Details: [UWB/Driver/pico_pi/README.md](../UWB/Driver/pico_pi/README.md).

---

### 4.2 Rover-Seite: Raspberry Pi 4 mit 3 Ankern

Am Rover messen 3 UWB-Anker per Laufzeitmessung (ToF) die Distanz zum getragenen Tag. Sie werden vom ROS-Paket [`uwb_package`](../ros2_ws/src/uwb_package/) direkt über SPI angesteuert.

#### 1. SPI ohne Kernel-Chip-Select aktivieren
Der Treiber steuert die Chip-Select-Leitungen selbst (GPIO8, GPIO7, GPIO16). In `/boot/firmware/config.txt` die Zeile `dtparam=spi=on` auskommentieren und am Dateiende ergänzen:
```text
dtoverlay=spi0-0cs
```
*(Falls `/dev/spidev0.0` nach dem Reboot fehlt, `dtparam=spi=on` wieder einkommentieren und `dtoverlay=spi0-0cs` darunter stehen lassen).*

Reboot durchführen:
```bash
sudo reboot
```

Prüfen, ob SPI aktiv ist:
```bash
ls -l /dev/spidev0.0                           # muss vorhanden sein
gpioinfo | grep '"GPIO8"\|"GPIO7"\|"GPIO16"'   # alle drei müssen "unused" zeigen
```

#### 2. Rechte und Echtzeitpriorität
```bash
ls -l /dev/spidev0.0 /dev/gpiochip0            # Gruppe ablesen, z. B. spi / gpio / dialout
sudo usermod -aG <gruppe> $USER                # für jede Gruppe

# Echtzeitpriorität für den Ranging-Prozess (Antwort an den Tag nach ca. 15 ms):
sudo groupadd -f realtime
sudo usermod -aG realtime $USER
echo '@realtime - rtprio 99' | sudo tee /etc/security/limits.d/realtime.conf
# neu anmelden, dann prüfen:
ulimit -r                                      # muss 99 zeigen
```

#### 3. Verdrahtung der 3 DWM3000EVB am Raspberry Pi 4
Alle Module hängen am selben SPI-Bus und am selben RSTn, jedes hat sein eigenes CSn und IRQ:

| DWM3000EVB Pin | Raspberry Pi 4 |
|---|---|
| SPI CLK | GPIO11 (Pin 23), alle Module |
| SPI MISO | GPIO9 (Pin 21), alle Module |
| SPI MOSI | GPIO10 (Pin 19), alle Module |
| SPI CSn | Modul 0: GPIO8 (Pin 24), Modul 1: GPIO7 (Pin 26), Modul 2: GPIO16 (Pin 36) |
| IRQ | Modul 0: GPIO5 (Pin 29), Modul 1: GPIO6 (Pin 31), Modul 2: GPIO13 (Pin 33) |
| 3V3 | 3V3 (Pin 1 oder 17), alle Module |
| GND | GND (z. B. Pin 6), alle Module |
| RSTn | GPIO25 (Pin 22), alle Module |
| WAKEUP | nicht anschließen |

**Jumper J1 auf jedem EVB auf „Up“.** Ohne angeschlossene IRQ-Leitungen empfängt der Node nichts. Andere Verkabelung: `PINS` in `uwb_package/driver/dw_platform/port.py` anpassen.

Einbauposition der Anker (relativ zu `base_link`): `anchor_positions` in [`uwb.launch.py`](../ros2_ws/src/uwb_package/launch/uwb.launch.py). Nach einem Umbau Positionen neu messen und `anchor_offsets` neu kalibrieren (siehe uwb_package README).

#### 4. Testprogramme (ohne ROS)
Nach `colcon build` und `source install/setup.bash`:
```bash
python3 -m uwb_package.examples.ex_02a_simple_rx            # Empfangstest, Gegenseite sendet
python3 -m uwb_package.examples.ex_01a_simple_tx            # Sendetest, Gegenseite empfängt
python3 -m uwb_package.examples.ex_05b_ds_twr_responder     # Entfernungsmessung, Gegenseite: Initiator
```
Liefert die Initialisierung `DEV_ID ... instead of 0xDECA0302`, antwortet das Modul nicht (Stromversorgung/J1, MISO, CSn prüfen).

---

## 5. Inbetriebnahme-Checkliste (Bring-Up Guide)

Folgen Sie dieser Checkliste bei der ersten Inbetriebnahme des Gesamtfahrzeugs:

- [ ] **1. Mechanik & Räder aufgebockt**: Rover steht stabil aufgebockt, Räder berühren den Boden nicht.
- [ ] **2. Hoverboard Standalone-Test**:
  - Hoverboard per Taster einschalten (Piepton ertönt).
  - Keine Rauch- oder Hitzeentwicklung am STM32 oder an den MOSFETs.
- [ ] **3. Serielle Verbindung prüfen**:
  - Masseverbindung (GND) zwischen Pi und Hoverboard vorhanden.
  - `ros2 launch hoverboard_demo_bringup hoverboard.launch.py` starten und mit dem PS4-Controller vorsichtig Gas geben.
  - Alternativ ohne ROS mit `hover_serial.py` kleine Werte (`speed = 50`) senden.
  - Beide Räder müssen sich synchron und ruhig in die richtige Richtung drehen.
- [ ] **4. Notaus-Verhalten testen**:
  - Während die Räder drehen, das UART-Kabel abziehen.
  - Die Motoren müssen nach ca. 0,8 Sekunden (`SERIAL_TIMEOUT`) stoppen.
  - Kommen keine `/cmd_vel`-Befehle mehr, setzt der `diff_drive_controller` die Geschwindigkeit nach 0,5 s (`cmd_vel_timeout`) auf null.
- [ ] **5. LiDAR-Sensor prüfen**:
  - `ros2 launch rplidar_ros rplidar.launch.py` starten.
  - In einem zweiten Terminal: `ros2 topic echo /scan`.
  - Hand vor den Sensor halten und Distanzänderung verifizieren.
- [ ] **6. Lokalisierung prüfen**:
  - `./start.sh` starten, in RViz die Startpose setzen.
  - Rover von Hand bzw. per Controller bewegen: Die Pose in RViz muss der Karte folgen.
- [ ] **7. UWB-Tracking testen**:
  - Tag (Pico) einschalten.
  - `ros2 launch uwb_package uwb.launch.py log_level:=debug` starten.
  - `ros2 topic echo /uwb/status` muss `ready` zeigen, im Log müssen Distanzen erscheinen (etwa 10 Runden/s).
- [ ] **8. Gesamtsystem auf dem Boden testen**:
  - Not-Aus-Schalter stets griffbereit halten!
  - Mit dem Tag langsam vor dem Rover hergehen; der Rover muss mit ca. 1,6–1,7 m Abstand folgen und vor Hindernissen bremsen.
  - Höchstgeschwindigkeit in der Nav2-Konfiguration niedrig halten (aktuell 0,5 m/s).

---

## 6. Troubleshooting & FAQ

### Problem 1: ST-Link meldet „Cannot connect to target“ oder „Target not halted“
- **Mögliche Ursache**: Chip ist schreibgeschützt, schlechte Masseverbindung oder unzureichende Stromversorgung.
- **Lösung**:
  - Prüfen Sie die Masseverbindung (GND).
  - Drücken Sie während des Verbindungsaufbaus kurz den Ein-/Ausschalter des Hoverboards.
  - Führen Sie `make unlock` mit OpenOCD durch oder setzen Sie den ROP mit dem STM32CubeProgrammer zurück.

### Problem 2: Motoren reagieren nicht auf serielle Befehle
- **Mögliche Ursache**: Vertauschte TX/RX-Leitungen, falsche Baudrate, falsches serielles Gerät oder falscher Start-Frame.
- **Lösung**:
  - TX des Pi muss an RX des Hoverboards, RX des Pi an TX des Hoverboards.
  - Baudrate muss exakt `115200` sein.
  - `device` in `ros2_control.xacro` prüfen (`/dev/ttyS0` für die GPIO-UART, `/dev/ttyUSB0` für einen USB-Adapter).
  - Start-Frame `0xABCD` prüfen.
  - Prüfen, ob der Benutzer in der Gruppe `dialout` ist (`sudo usermod -a -G dialout $USER`).

### Problem 3: Das Hoverboard piept kontinuierlich
- **Mögliche Ursache**: Timeout wegen fehlender UART-Befehle oder Unterspannungsschutz der Batterie.
- **Lösung**:
  - Akkuspannung mit dem Multimeter messen.
  - Bei aktiver `VARIANT_USART` erwartet das Board laufend neue Befehle. Läuft `hoverboard.launch.py`, sendet ros2_control sie automatisch.

### Problem 4: `Permission denied: '/dev/ttyS0'`, `'/dev/ttyUSB0'` oder `'/dev/spidev0.0'`
- **Lösung**:
  - Dialout-Gruppe: `sudo usermod -a -G dialout $USER`
  - Temporär für Tests: `sudo chmod 666 /dev/ttyS0` bzw. `/dev/spidev0.0`
  - Bei SPI: Sicherstellen, dass `python3-spidev` und `python3-lgpio` installiert sind und der Benutzer Zugriff auf `/dev/gpiochip0` hat.

### Problem 5: UWB-Node findet einen Anker nicht oder bekommt keine Distanzen
- **Lösung**:
  - Tag zuerst starten, dann `uwb.launch.py`.
  - Alle drei IRQ-Leitungen angeschlossen? Ohne IRQ empfängt der Node nichts.
  - Nur ein Modul angeschlossen: `anchor_addresses: [1]` im Launch-File setzen und den Tag auf einen Anker einstellen.
  - Warnung `no real-time priority`: Echtzeitpriorität einrichten (siehe 4.2, Schritt 2).
  - `no transform base_link -> map`: Startpose in RViz setzen.
