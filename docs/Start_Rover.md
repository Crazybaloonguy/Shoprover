# Shoprover starten (echter Rover)

Kurzanleitung für den Betrieb: Rover einschalten, Software auf dem Raspberry Pi starten, Web-Leitstand auf dem PC öffnen. Einmalige Installation und Hardware: [Build.md](Build.md).

**Auf dem Pi läuft:** LiDAR, Antrieb, Nav2 mit **MPPI** (`config/nav2_mppi.yaml`), AMCL mit einer Karte aus `map/`, Fernsteuerung (`mode_manager`, `loop_node`, `config_server`). Die Zenoh-Bridge läuft dort als Dienst.
**Auf dem PC läuft:** der Web-Leitstand im Docker-Container, verbunden über die Zenoh-Bridge (TCP 7447).

## Einmalig

| Wo | Was |
|---|---|
| Pi | Repo nach `~/Shoprover` klonen, `./install.sh` (ROS-Pakete, Zenoh-Bridge als Dienst, Workspace bauen) |
| PC | Docker installieren, Repo klonen |

## 1. Pi: Software starten

```bash
ssh shoprover@<IP des Pi>        # IP: hostname -I auf dem Pi
cd ~/Shoprover
git pull                         # neuester Stand
cd ros2_ws && colcon build --symlink-install && cd ..   # nur nötig, wenn sich Code geändert hat
./start.sh                       # Karte semcon, MPPI
```

Varianten (Umgebungsvariablen vor `./start.sh`, kombinierbar):

| Aufruf | Wirkung |
|---|---|
| `MAP=shoprover ./start.sh` | andere Karte aus `map/` (Standard: `semcon`) |
| `NAV2=rpp ./start.sh` | Regulated Pure Pursuit statt MPPI (`config/nav2_amcl_new.yaml`) |
| `INITIAL_MODE=uwb ./start.sh` | gleich im Modus „UWB folgen“ starten (Standard: `idle`) |
| `CONTROL=0 ./start.sh` | ohne Fernsteuerung (UWB/Loop von Hand starten) |

`start.sh` zeigt am Anfang, welche Nav2-Datei und welche Karte es lädt (`>>> Nav2-Konfiguration`, `>>> Karte`). Beenden mit **Strg+C**, das beendet alle Teile.

## 2. PC: Web-Leitstand starten

```bash
cd Shoprover/DockerDemoRover
ROVER_HOST=<IP des Pi> docker compose -f docker-compose.pc.yml up -d --build
```

Windows (PowerShell): `$env:ROVER_HOST="<IP des Pi>"; docker compose -f docker-compose.pc.yml up -d --build`

Ohne `docker compose` (nur `docker`):

```bash
docker build -t shoprover-web-demo .
docker run -d --name shoprover-web-pc --restart unless-stopped -p 8080:8080 \
  -e ROVER_HOST=<IP des Pi> -e ROVER_PORT=7447 -e ROS_DOMAIN_ID=0 \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e SIM=0 -e FOOTPRINT=1.02x0.62 \
  shoprover-web-demo
```

Browser: **http://localhost:8080**, vom Tablet `http://<IP des PCs>:8080`. Oben rechts muss **„verbunden“** stehen. PC und Pi können in beliebiger Reihenfolge starten, der Container versucht es alle 3 s neu.

## 3. Im Leitstand

1. **Startpose setzen:** Werkzeug „⌖ Startpose“, auf der Karte dorthin klicken, wo der Rover steht, und in Blickrichtung ziehen. Erst danach passen LiDAR-Punkte und Karte zusammen.
2. **Modus wählen:** Stopp, Manuell (Joystick), UWB folgen (Person mit Tag), Loop (Checkpoints).
3. **Loop:** Checkpoints auf der Karte setzen, „An Rover senden“ (gespeichert in `config/loop_points.yaml`), „Loop starten“.
4. **Einstellungen (⚙):** Geschwindigkeit (MPPI `vx_max`), Drehrate (`wz_max`), Abstände usw. live ändern; mit Haken auch in die Datei schreiben.
5. **STOPP** (rot, oben rechts) hält den Rover sofort an.

## Karte wechseln

| Wann | Wie |
|---|---|
| beim Start | `MAP=shoprover ./start.sh` |
| im laufenden Betrieb | auf dem Pi in einem zweiten Terminal `./change_map.sh shoprover` (ohne Name: Liste der Karten) |

Nach einem Wechsel im Betrieb: **Startpose neu setzen**. Loop-Checkpoints gehören zu einer Karte: in `config/loop_points.yaml` stehen Koordinaten der Karte, mit der sie gesetzt wurden, also nach dem Wechsel neu setzen.

Neue Karte: mit `slam_toolbox` aufnehmen ([Build.md, „Neue Karte aufnehmen“](Build.md)), `.yaml` und `.pgm` nach `map/` legen, committen. Dann steht sie unter ihrem Dateinamen für `MAP=` und `change_map.sh` bereit.

Ohne Rover testen: Simulation auf dem PC mit derselben Karte, `SIM_MAP=shoprover docker compose -f docker-compose.sim.yml up -d` ([DockerDemoRover/README.md](../DockerDemoRover/README.md)).

## Fehlersuche

| Problem | Lösung |
|---|---|
| Leitstand zeigt nicht „verbunden“ | auf dem Pi `systemctl status zenoh-bridge-ros2dds`; IP in `ROVER_HOST` prüfen; Port 7447 im WLAN offen? |
| Karte da, Rover steht daneben / springt | Startpose setzen |
| Rover fährt nicht | Modus nicht „Stopp“? Hoverboard an? `start.sh`-Ausgabe auf Fehler prüfen |
| `FEHLER: Karte ... nicht gefunden` | Name ohne `.yaml`, Datei muss in `map/` liegen: `ls map/` |
| „Control loop missed its desired rate“ | MPPI zu langsam für den Pi: `batch_size` in `config/nav2_mppi.yaml` senken (z. B. 750) |
| Einstellungsregler zeigen „–“ | `start.sh` mit `CONTROL=1` (Standard) starten, sonst läuft der `config_server` nicht |
