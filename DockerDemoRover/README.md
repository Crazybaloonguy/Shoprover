# Shoprover – Web-Leitstand (Docker)

Eine **3D-Webseite** (three.js), mit der man den Shoprover live **sieht und steuert** – schöner als RViz und auf jedem Gerät mit Browser (Laptop am Beamer, Tablet, Handy):

- **3D-Szene**: Karte mit hochgezogenen Wänden, der Rover als 3D-Modell aus `3dModels/Shoprover/ShoproverrahmenSTL.stl` (mit Rädern, LiDAR und den UWB-Gehäusen aus `3dModels/UWB/`), LiDAR-Punkte, geplanter Weg, nächste Fahrbewegung, Ziel, Person mit UWB-Tag, Loop-Checkpoints, optional Costmap
- **Modus wechseln**: Stopp · Manuell · UWB folgen (navigate / hybrid / following) · Loop
- **Manuell fahren**: Joystick auf dem Bildschirm (Touch) oder `W A S D` / Pfeiltasten
- **Checkpoints setzen**: auf den Boden klicken, Punkte ziehen, umbenennen, löschen, „An Rover senden“ (wird auf dem Rover in `config/loop_points.yaml` gespeichert), Loop starten/anhalten
- **Ziel anfahren** und **Startpose setzen** (wie „Nav2 Goal“ / „2D Pose Estimate“ in RViz)
- **STOPP**-Knopf (oder Leertaste): Modus Stopp, Geschwindigkeit 0, alle Nav2-Ziele abgebrochen
- Kamera: Verfolgen · Draufsicht · Frei; Telemetrie und Datenquellen rechts

Die ältere 2D-Ansicht gibt es weiter unter `/2d/`.

Es gibt zwei Betriebsarten:

| Modus | Wofür | Start |
|---|---|---|
| **PC** (empfohlen) | Webserver auf dem PC, der Pi gibt nur die Daten über die Zenoh-Bridge weiter (spart CPU auf dem Pi) | Pi: `./start.sh` wie immer · PC: `ROVER_HOST=<IP des Pi> docker compose -f docker-compose.pc.yml up -d --build` |
| **Live auf Linux** | Container auf dem Pi oder einem Linux-Rechner im selben ROS-Netz | `docker compose up -d` |
| **Simulation** | Demo ohne Hardware (Laptop, Beamer) – simulierter Supermarkt, eine Person läuft durch die Gänge, der Rover folgt | `docker compose -f docker-compose.sim.yml up -d` |

Danach im Browser öffnen: **http://localhost:8080** (bzw. `http://<IP-des-Rechners>:8080` von einem anderen Gerät, z. B. Tablet oder Handy im selben WLAN).

---

## Aufbau

```mermaid
flowchart LR
    subgraph Rover["Shoprover (ROS 2 Jazzy)"]
        T["/map /scan /tf /plan /local_plan<br/>/goal_update /uwb/tag_pose ..."]
        M["mode_manager + loop_node<br/>(rover_control.launch.py)"]
    end
    subgraph C["Docker-Container shoprover-web-demo"]
        N["web_bridge.py<br/>ROS-2-Node + HTTP-Server"]
        S["static/<br/>3D-Webseite (three.js)"]
        F["fake_rover.py<br/>(nur Simulation)"]
    end
    B["Browser"]
    T -- "DDS (ROS 2)" --> N
    F -. "DDS" .-> N
    N -- "REST /api/state<br/>/api/map.png" --> B
    B -- "POST /api/mode, /api/cmd_vel,<br/>/api/checkpoints ..." --> N
    N -- "/rover/set_mode, /cmd_vel_nav,<br/>/loop/set_checkpoints ..." --> M
    S --> B
```

- `app/web_bridge.py` ist ein normaler **ROS-2-Node** (rclpy). Er abonniert die Topics, rechnet über TF alles in den Frame `map` um und bietet einen kleinen **REST**-Server an. Die Umrechnung passiert im Node, deshalb braucht der Browser kein ROS (kein rosbridge, kein TF im Browser).
- `app/static/` ist die Webseite (three.js liegt in `static/vendor/`, kein Internet nötig). Sie fragt `/api/state` fünfmal pro Sekunde ab und schickt Befehle per `POST`.
- Auf dem Rover schaltet der **`mode_manager`** (controller_package) zwischen den Modi um: Er startet und beendet `uwb.launch.py` als eigenen Prozess und sagt dem `loop_node`, ob er fahren soll. So sendet immer nur einer Ziele an Nav2.
- `app/fake_rover.py` simuliert den Rover mit denselben Topics und Modi wie das echte System (nur mit `SIM=1`).

## Leitstand auf dem PC (empfohlen)

Der Pi ist mit Nav2, LiDAR und UWB schon gut ausgelastet. Deshalb läuft der Webserver (dieser Container) auf einem PC. Auf dem Pi bleibt alles wie es ist (`start.sh`). Dazu kommt nur die **[zenoh-bridge-ros2dds](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds)** (ein schlankes Rust-Programm, ca. 1 % CPU im Test gegenüber ca. 8 % für den Python-Leitstand auf einem Desktop-PC). Sie gibt nur die Topics weiter, die der Leitstand braucht, über **eine TCP-Verbindung** auf Port 7447 (Liste und Frequenzgrenzen: `config/zenoh_bridge_pi.json5`). Das geht auch mit Docker Desktop unter Windows, wo die normale ROS-2-Suche (Multicast) aus einem Container nicht funktioniert.

```mermaid
flowchart LR
    subgraph Pi["Raspberry Pi"]
        R["start.sh: Nav2, LiDAR, UWB,<br/>mode_manager, loop_node, config_server"] <-- DDS --> Z1["zenoh-bridge-ros2dds<br/>(Dienst, :7447)"]
    end
    subgraph PC["PC (Docker)"]
        Z2["zenoh-bridge-ros2dds<br/>(Client)"] <-- "DDS (nur im Container)" --> W["web_bridge.py"]
    end
    Z1 <-- "TCP 7447" --> Z2
    W -- ":8080" --> B["Browser / Tablet"]
```

1. **Pi** (einmalig): `./install.sh` installiert die Bridge (Version 1.9.0, auf `hold` gesetzt) und richtet sie als **systemd-Dienst** ein. Sie läuft ab dem Booten, unabhängig von `start.sh`. Prüfen: `systemctl status zenoh-bridge-ros2dds`. Nach Änderungen an `config/zenoh_bridge_pi.json5`: `sudo systemctl restart zenoh-bridge-ros2dds`. IP des Pi: `hostname -I`.
2. **PC**:
   ```powershell
   cd Shoprover\DockerDemoRover
   $env:ROVER_HOST="192.168.0.42"            # IP des Pi
   docker compose -f docker-compose.pc.yml up -d --build
   ```
   Unter Linux/macOS: `ROVER_HOST=192.168.0.42 docker compose -f docker-compose.pc.yml up -d --build`. Oder `ROVER_HOST=192.168.0.42` in eine Datei `.env` in diesem Ordner schreiben.
3. Browser: **http://localhost:8080**, vom Tablet `http://<IP des PCs>:8080`.

Ist der Pi noch nicht erreichbar, versucht der Container es alle 3 s erneut. PC und Pi können also in beliebiger Reihenfolge starten. Die Bridge-Version im Container (`ZENOH_VERSION` im `Dockerfile`) muss zur Version auf dem Pi passen.

Bricht das WLAN ab, kommen keine Joystick-Befehle mehr an und der `velocity_smoother` hält den Rover nach 1 s an.

## Einstellungen (⚙ oben rechts)

Im Fenster **Einstellungen** stellt man den Rover live ein, ohne Terminal auf dem Pi. Dahinter steht der `config_server` auf dem Pi (`controller_package/config_server.py`, startet mit `rover_control.launch.py`).

| Reiter | Was | Wirkt |
|---|---|---|
| **Fahren** | Fahrgeschwindigkeit, Höchstgeschwindigkeit und Drehrate (Smoother), Drehen auf der Stelle (bei MPPI: `FollowPath.vx_max` und `wz_max` statt `desired_linear_vel` und `rotate_to_heading_angular_vel`), Zieltoleranz, Sicherheitsabstand Planer/Controller (`inflation_radius`), Bremszeit des Collision Monitors | **sofort** am laufenden Nav2 |
| **UWB folgen** | Ziel vor der Person, Anhalten bei Abstand, neues Ziel ab Bewegung, Ziel-Takt, Abstand Following Server | beim **nächsten Start** von „UWB folgen“ (Knopf „neu starten“) |
| **Loop** | Wartezeit vor neuem Versuch, Versuche bis zum Überspringen | **sofort** |
| **Dateien** | alle `*.yaml` in `config/` im Editor (z. B. `nav2_mppi.yaml` komplett) | beim nächsten Start von `start.sh` bzw. des Modus |

- Mit dem Haken „Auch in die Datei schreiben“ (Standard) bleibt ein Wert nach einem Neustart erhalten. Nav2-Werte landen in der Datei, die `start.sh` an Nav2 gibt (Standard `config/nav2_mppi.yaml`, mit `NAV2=rpp` `config/nav2_amcl_new.yaml`), UWB- und Loop-Werte in `config/rover_params.yaml`.
- Geändert wird nur die eine Zeile, Kommentare bleiben erhalten. Die alte Fassung liegt als `<datei>.bak` daneben (nicht im Git).
- Grenzen (z. B. Fahrgeschwindigkeit 0,1 … 1,0 m/s) prüft der Pi. Der Editor speichert nur gültiges YAML.
- Welche Werte es gibt, steht in `PARAMS` in `config_server.py`. Weitere Werte dort eintragen.
- Die Änderungen landen im Git-Arbeitsordner auf dem Pi. Gute Werte also dort committen, sonst überschreibt sie das nächste `git pull`.

In der Simulation läuft der echte `config_server` auf einer Kopie von `config/`. Fahrgeschwindigkeit und Höchstgeschwindigkeiten wirken dort sofort auf den simulierten Rover, die Dateien im Repo bleiben unverändert.

## Leitstand auf dem Pi oder einem Linux-Rechner (ohne Zenoh)

Der Container muss im selben ROS-2-Netz laufen wie der Rover. Am einfachsten **direkt auf dem Raspberry Pi** (Docker für arm64 wird unterstützt) oder auf einem **Linux**-Laptop im selben WLAN.

```bash
# einmalig Docker installieren (Raspberry Pi / Ubuntu):
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker $USER      # neu anmelden

# im Shoprover-Repo (auf dem Pi z. B. ~/Shoprover):
cd ~/Shoprover/DockerDemoRover
docker compose up -d --build
```

`./start.sh` im Repo startet Nav2 und die Fernsteuerung (`rover_control.launch.py`); den Container hier startet man auf dem Pi zusätzlich selbst. Er kostet dort spürbar CPU, deshalb ist der PC-Betrieb oben der Standard.

Die Fernsteuerung von Hand (auf dem Rover, Nav2 läuft):

```bash
ros2 launch controller_package rover_control.launch.py
# Optionen: initial_mode:=idle|manual|loop|uwb  uwb_follow_mode:=navigate|hybrid|following
```

`uwb.launch.py` und `loop.launch.py` dann **nicht** von Hand starten, das macht der `mode_manager` beim Moduswechsel. Ohne `rover_control.launch.py` zeigt die Seite trotzdem alles an und man kann manuell fahren; nur die Modus-Knöpfe haben dann keine Wirkung.

> **Achtung:** Die Seite hat keine Anmeldung. Wer sie im WLAN öffnen kann, kann den Rover fahren lassen. Nur in einem eigenen WLAN betreiben, sonst `CONTROL=0` setzen (nur anschauen).

Die Webseite zeigt die Daten, sobald sie ankommen. Ohne gesetzte Startpose (RViz „2D Pose Estimate“) gibt es kein TF `map → base_link`; die Seite zeigt den Rover dann im Frame `odom` an.

Der Container nutzt `network_mode: host`, damit DDS die Topics findet. Das funktioniert unter **Linux**. Unter Docker Desktop (Windows/macOS) ist das Host-Netzwerk eingeschränkt, dort nur den Simulationsmodus verwenden.

Stoppen: `docker compose down`

### Wichtige Einstellungen (`docker-compose.yml`, Umgebungsvariablen)

| Variable | Standard | Bedeutung |
|---|---|---|
| `ROS_DOMAIN_ID` | `0` | muss gleich sein wie auf dem Rover |
| `ROVER_HOST` / `ROVER_PORT` | – / `7447` | nur PC-Betrieb: Adresse der Zenoh-Bridge auf dem Pi |
| `ZENOH_LOG` | `error` | Log-Stufe der Bridge im Container (`info` zur Fehlersuche) |
| `WEB_PORT` | `8080` | Port der Webseite |
| `FOOTPRINT` | `1.02x0.62` | Länge x Breite des gezeichneten Rovers (m), wie in `config/nav2_*.yaml` |
| `FIXED_FRAME` / `ODOM_FRAME` / `BASE_FRAME` | `map` / `odom` / `base_link` | Frames |
| `TOPIC_MAP` | `/map` | Karte |
| `TOPIC_COSTMAP` | `/global_costmap/costmap` | Costmap |
| `TOPIC_SCAN` | `/scan` | LiDAR |
| `TOPIC_ODOM` | `/hoverboard_base_controller/odom` | Geschwindigkeit |
| `TOPIC_PLAN` | `/plan` | globaler Pfad (planner_server) |
| `TOPIC_LOCAL_PLAN` | `/local_plan` | lokale Trajektorie (controller_server) |
| `TOPIC_LOCAL_PLAN_ALT` | `/received_global_plan` | zweite Quelle dafür (Regulated Pure Pursuit veröffentlicht hier den Pfadabschnitt, dem er gerade folgt) |
| `TOPIC_GOAL` / `TOPIC_GOAL_POSE` | `/goal_update` / `/goal_pose` | Ziel vom uwb_node / aus RViz |
| `TOPIC_TAG` | `/uwb/tag_pose` | Position der Person |
| `TOPIC_UWB_STATUS` | `/uwb/status` | UWB-Zustand |
| `TOPIC_NAV_STATUS` | `/navigate_to_pose/_action/status` | Status der Navigation |
| `TOPIC_FOLLOW_STATUS` | `/follow_object/_action/status` | Status des Following Servers |
| `TOPIC_LOOP_POINTS` / `TOPIC_LOOP_CURRENT` / `TOPIC_LOOP_STATUS` | `/loop/checkpoints` / `/loop/current` / `/loop/status` | Checkpoints des Loop-Modus (`controller_package loop_node`), nummeriert auf der Karte, der aktuelle hervorgehoben |
| `TOPIC_LOOP_JSON` | `/loop/checkpoints_json` | Checkpoints mit Namen, Wartezeit, läuft/steht (vom `loop_node`) |
| `TOPIC_MODE` / `TOPIC_SET_MODE` | `/rover/mode` / `/rover/set_mode` | Modus lesen / setzen (`mode_manager`) |
| `TOPIC_CMD_VEL` | `/cmd_vel_nav` | Manuelles Fahren. Geht wie die Befehle des Nav2-Controllers durch `velocity_smoother` und `collision_monitor` (Hindernisstopp bleibt aktiv) |
| `CMD_VEL_STAMPED` | `1` | `TwistStamped` senden (Nav2 mit `enable_stamped_cmd_vel: true`), `0` = `Twist` |
| `MAX_VX` / `MAX_WZ` | `0.5` / `1.0` | Höchstgeschwindigkeit beim manuellen Fahren (m/s, rad/s) |
| `CMD_TIMEOUT` | `0.5` | s ohne neuen Joystick-Befehl, dann wird angehalten (z. B. WLAN weg) |
| `TOPIC_LOOP_SET` / `TOPIC_LOOP_CMD` | `/loop/set_checkpoints` / `/loop/command` | Checkpoints senden / Loop starten und anhalten |
| `TOPIC_GOAL_OUT` / `TOPIC_INITIALPOSE` | `/goal_pose` / `/initialpose` | Ziel anfahren / Startpose setzen |
| `CANCEL_ACTIONS` | `navigate_to_pose,follow_object` | Actions, deren Ziele STOPP abbricht |
| `CONTROL` | `1` | `0` = nur anschauen, alle Steuerbefehle gesperrt (z. B. für ein öffentliches Display) |
| `STATE_PERIOD` | `0.2` | s zwischen zwei Zuständen |
| `COSTMAP_PERIOD` | `1.0` | s zwischen zwei Costmap-Bildern |

`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` ist im Image gesetzt: Fast DDS nutzt sonst Shared Memory, das zwischen Container und Host nicht funktioniert (Topics sichtbar, aber keine Daten).

## Simulation (Demo ohne Rover)

```bash
cd DockerDemoRover
docker compose -f docker-compose.sim.yml up -d --build
# http://localhost:8080
docker compose -f docker-compose.sim.yml down     # stoppen
```

Läuft auch unter Docker Desktop auf Windows. Die Simulation nutzt `ROS_DOMAIN_ID=42` und nur localhost, sie stört also keinen echten Rover im selben Netz. Simuliert werden: ein Markt mit drei Regalreihen, ein Einkaufswagen, ein anderer Kunde und eine Person, die die Gänge abläuft und an manchen Regalen stehen bleibt.

Alle Modi gehen auch in der Simulation: UWB folgen (Startmodus, `SIM_INITIAL_MODE`), Loop mit vier vorgegebenen Checkpoints, manuell fahren, Ziel anfahren, Startpose setzen. Statt Nav2 plant ein kleiner A*-Planer den Weg, mit denselben Grenzen wie die echte Konfiguration (0,5 m/s, 1,6 m Abstand zur Person). Fährt der Rover gegen ein Hindernis, hält er an (wie der `collision_monitor`). Checkpoints der Simulation liegen nur im Speicher.

`app/static/` ist in den Container eingebunden: Änderungen an der Webseite wirken nach F5 ohne Neubau.

### Simulation mit aufgezeichneter Karte

Statt des eingebauten Supermarkts kann die Simulation eine Karte aus `map/` laden (Format des Nav2 `map_server`: `.yaml` + `.pgm`):

```bash
SIM_MAP=semcon docker compose -f docker-compose.sim.yml up -d
```

| Variable | Standard | Bedeutung |
|---|---|---|
| `SIM_MAP` | leer | Name einer Karte in `map/` (`semcon`, `shoprover`) oder Pfad zu einer `.yaml` im Container; leer = Supermarkt |
| `SIM_CHECKPOINTS` | `/shoprover/config/loop_points.yaml` | Checkpoints für diese Karte |
| `SIM_NAV2` | `/shoprover/config/nav2_mppi.yaml` | Nav2-Datei des Rovers: Geschwindigkeit, Drehrate, Beschleunigung, Inflation, Footprint und Zieltoleranz der Simulation kommen von dort (MPPI: `vx_max`, `wz_max`, `ax_max`, `az_max`). Für RPP `/shoprover/config/nav2_amcl_new.yaml` |

- **Checkpoints:** aus `config/loop_points.yaml`, wenn dort Punkte stehen und alle auf freier Fläche der Karte liegen. Sonst wählt die Simulation selbst 4 weit auseinanderliegende, erreichbare Punkte (`P1` … `P4`) und schreibt sie ins Log (`docker logs`).
- **Person:** läuft die Runde über die Checkpoints (Weg per A*) und bleibt an jedem 3 s stehen. **Rover** startet am ersten Checkpoint.
- Unbekannte Bereiche der Karte (grau) gelten als Wand. Einkaufswagen und anderer Kunde gibt es nur im Supermarkt.
- Neue Karte: `.yaml` und `.pgm` nach `map/` legen und den Container mit dem neuen `SIM_MAP` neu starten, ein Neubau ist nicht nötig.

## REST-API

| Pfad | Inhalt |
|---|---|
| `GET /api/state` | aktueller Zustand als JSON (siehe unten) |
| `GET /api/map.png` | Karte als PNG (obere Zeile = größtes y) |
| `GET /api/costmap.png` | Costmap als transparentes PNG |
| `GET /api/health` | `ok` |
| `POST /api/mode` | `{"mode": "idle\|manual\|loop\|uwb", "follow_mode": "navigate\|hybrid\|following"}` |
| `POST /api/cmd_vel` | `{"vx": 0.3, "wz": 0.0}` – nur im Modus `manual`, alle 0,1 s senden |
| `POST /api/stop` | alles anhalten |
| `POST /api/checkpoints` | `{"points": [{"name": "Kasse", "x": 1.2, "y": -0.5, "yaw": 1.57, "wait": 5}]}` (`yaw`, `wait` optional) |
| `POST /api/loop` | `{"command": "start\|stop\|restart"}` |
| `POST /api/goal`, `POST /api/initialpose` | `{"x": 3.0, "y": 1.0, "yaw": 0.0}` im Frame `map` |
| `GET /api/config` | Einstellungen: `{key: {label, unit, min, max, step, live, saved, file, applies}}` |
| `GET /api/config/files` | `{"dir": ..., "files": {name: Inhalt}}` aller YAML-Dateien in `config/` |
| `POST /api/config/set` | `{"key": "nav.speed", "value": 0.3, "save": true}` – wartet auf die Antwort des Pi |
| `POST /api/config/write` | `{"file": "rover_params.yaml", "content": "..."}` |

Auszug aus `/api/state` (alle Koordinaten in m im Frame `frame`):

```json
{
  "mode": "Live", "frame": "map",
  "robot": {"x": 3.1, "y": 1.0, "yaw": 0.0, "vx": 0.42, "wz": 0.0},
  "scan": [[x, y], ...],
  "plan": [[x, y], ...], "local_plan": [[x, y], ...],
  "goal": {"x": 5.2, "y": 1.0, "dist": 2.1},
  "tag":  {"x": 6.2, "y": 1.0, "dist": 3.1},
  "nav_status": "aktiv", "uwb_status": "ready: ...",
  "map": {"version": 1, "width": 885, "height": 473, "resolution": 0.05, "origin": [x, y, yaw]},
  "topics": {"/scan": 0.12, "/plan": null}
}
```

`topics` gibt das Alter der letzten Nachricht in Sekunden an (`null` = noch nie empfangen).

## Fehlersuche

| Problem | Lösung |
|---|---|
| PC: „nicht erreichbar, neuer Versuch“ im Log (`docker logs shoprover-web-pc`) | Läuft die Bridge auf dem Pi (`systemctl status zenoh-bridge-ros2dds`)? Stimmt `ROVER_HOST`? Port 7447 frei (Firewall auf dem Pi)? `ZENOH_LOG=info` für Details |
| PC: verbunden, aber ein Topic „fehlt“ | Steht es in `config/zenoh_bridge_pi.json5` unter `allow`? Neue Topics dort eintragen, dann `sudo systemctl restart zenoh-bridge-ros2dds` |
| Einstellungen: „config_server nicht erreichbar“ | Läuft `start.sh` mit `CONTROL=1` (Standard)? `ros2 node list` auf dem Pi zeigt `/config_server`? |
| Einstellung „Node läuft nicht“ | Der Node (z. B. `loop_node`, Nav2) läuft gerade nicht. Der Wert wird trotzdem gespeichert und gilt beim nächsten Start |
| Seite zeigt „verbunden, kein Rover“ | `ROS_DOMAIN_ID` gleich wie auf dem Rover? Läuft der Container mit `network_mode: host` unter Linux? |
| Topics in der Liste „fehlt“ | `docker exec -it shoprover-web-demo bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic list"` – sind die Topics im Container sichtbar? Topic-Namen ggf. per Umgebungsvariable anpassen. |
| Kein Pfad sichtbar | Nav2 veröffentlicht `/plan` nur während einer Navigation. Welche Topic die „nächste Fahrbewegung“ liefert, hängt vom Controller ab: mit `ros2 topic list | grep -i plan` nachsehen und `TOPIC_LOCAL_PLAN` setzen. |
| Rover springt / steht neben der Karte | Startpose in RViz setzen (AMCL) |
| Änderungen an `app/` wirken nicht | Dateien sind ins Image kopiert: `docker compose up -d --build` (in der Simulation ist `app/static` eingebunden) |
| Modus-Knöpfe ohne Wirkung, Hinweis „Kein mode_manager gefunden“ | auf dem Rover `ros2 launch controller_package rover_control.launch.py` starten |
| UWB-Modus springt auf „Fehler“ | `uwb.launch.py` hat sich beendet (Tag aus? Anker nicht registriert?). Log im Terminal von `rover_control.launch.py` |
| Joystick bewegt den Rover nicht | Modus „Manuell“ gewählt? `ros2 topic echo /cmd_vel_nav` prüfen; `CMD_VEL_STAMPED` passend zu `enable_stamped_cmd_vel`? |
| 3D-Ansicht ruckelt auf dem Tablet | Ebenen „Wände“ und „LiDAR“ abschalten |
