uwb_package
---

ROS 2 (Jazzy) Paket für die UWB-Anchors (Qorvo DW3000 auf einem DWM3000EVB) am Raspberry Pi 4 mit
Ubuntu 24.04. Der Node initialisiert den DW3000, registriert die Anchors beim Tag (Handshake), beantwortet
danach die Abstandsmessungen des Tags und veröffentlicht Zustand und Abstände.

| Datei / Ordner | Inhalt |
|---|---|
| `uwb_package/uwb_node.py` | Node: DW3000 starten, Anchors beim Tag registrieren |
| `uwb_package/uwb_publisher.py` | Publisher für die UWB-Daten |
| `uwb_package/uwb_driver.py` | Initialisiert den DW3000 für den Node |
| `uwb_package/ranging_process.py` | Eigener Prozess für die DW3000 (Registrieren, Antworten), schickt die Distanzen an den Node |
| `uwb_package/driver/` | DW3000-Treiber für den Pi |
| `uwb_package/driver/decadriver/` | DW3000-Registertreiber |
| `uwb_package/driver/dw_platform/` | Pi-spezifisch: Pins, SPI, Reset, IRQ |
| `uwb_package/driver/commmunication_utils.py` | Nachrichten senden und empfangen |
| `uwb_package/driver/handshake.py` | Registrierung der Anchors beim Tag |
| `uwb_package/driver/ranging.py` | Abstandsmessung Tag ↔ Anchor (Double-Sided Two-Way Ranging) |
| `uwb_package/examples/` | Testprogramme ohne ROS (Senden, Empfangen, Entfernungsmessung) |
| `launch/uwb.launch.py` | Startet den Node mit seinen Parametern |

Note: Nachrichtenformat (`commmunication_utils.py`), Handshake (`handshake.py`) und Funk-Konfiguration
(`uwb_driver.py`) müssen zum Tag passen.

---
## Einrichtung des Raspberry Pi

1. Pakete installieren

   ```bash
   sudo apt install python3-spidev python3-lgpio
   ```

2. SPI ohne Kernel-Chip-Select aktivieren

   Der Treiber steuert CSn selbst über GPIO8, GPIO7 und GPIO16. Damit der Kernel GPIO8 und GPIO7
   (CE0/CE1) nicht belegt, in `/boot/firmware/config.txt` die Zeile `dtparam=spi=on` auskommentieren
   und am Ende ergänzen:

   ```
   dtoverlay=spi0-0cs
   ```

   Danach neu starten und prüfen:

   ```bash
   ls /dev/spidev0.0                          # muss vorhanden sein
   gpioinfo | grep '"GPIO8"\|"GPIO7"\|"GPIO16"'   # alle drei müssen "unused" zeigen
   ```

   Note: Fehlt `/dev/spidev0.0`, `dtparam=spi=on` wieder einkommentieren und `dtoverlay=spi0-0cs` darunter stehen lassen.

3. Zugriff ohne `sudo`

   Der Benutzer braucht Zugriff auf `/dev/spidev0.0` und `/dev/gpiochip0`:

   ```bash
   ls -l /dev/spidev0.0 /dev/gpiochip0       # Gruppe ablesen, z. B. spi / gpio / dialout
   sudo usermod -aG <gruppe> $USER           # für jede Gruppe, danach neu anmelden
   ```

4. DWM3000EVBs mit dem Pi verkabeln

   Alle Module hängen am selben SPI-Bus und am selben RSTn, jedes hat seinen eigenen CSn:

   | DWM3000EVB | Raspberry Pi 4 |
   |---|---|
   | SPI CLK | GPIO11 (Pin 23), alle Module |
   | SPI MISO | GPIO9 (Pin 21), alle Module |
   | SPI MOSI | GPIO10 (Pin 19), alle Module |
   | SPI CSn | Modul 0: GPIO8 (Pin 24), Modul 1: GPIO7 (Pin 26), Modul 2: GPIO16 (Pin 36) |
   | 3V3 | 3V3 (Pin 1 oder 17), alle Module |
   | GND | GND (z. B. Pin 6), alle Module |
   | RSTn | GPIO25 (Pin 22), alle Module |
   | IRQ | Modul 0: GPIO5 (Pin 29), Modul 1: GPIO6 (Pin 31), Modul 2: GPIO13 (Pin 33) |
   | WAKEUP | nicht anschließen (wird nicht gebraucht) |

   **Jumper J1 auf jedem EVB auf „Up“** stellen, damit die Module die 3,3 V vom Pi bekommen.

   Note: Der Node arbeitet mit Interrupts: Jedes Modul meldet über seine IRQ-Leitung, wenn ein Frame
   angekommen ist oder ein Empfang abgelaufen bzw. fehlgeschlagen ist („Frame gesendet“ ist bewusst aus, dabei ist
   nichts zu tun). Ein Thread schläft im Kernel, bis eine
   steigende Flanke kommt, und arbeitet erst dann das Ereignis ab. Ohne angeschlossene IRQ-Leitungen
   empfängt der Node nichts.

   Note: Jedes Modul filtert Frames in Hardware (PAN-ID 0xDECA + eigene Anchor-Adresse): Frames für die
   anderen Anchors verwirft der DW3000 selbst, ohne Interrupt, und sein Empfänger bleibt an. So hört jedes
   Modul sofort den nächsten POLL, auch wenn der Pi gerade ein anderes Modul bedient.

   Note: GPIO-Nummer und Pin-Nummer nicht verwechseln: GPIO25 ist Pin 22, Pin 25 ist GND.

   Andere Verkabelung: `PINS` in `uwb_package/driver/dw_platform/port.py` anpassen.

5. Echtzeit-Priorität für den Ranging-Prozess erlauben

   Der Tag erwartet die Antwort auf seinen POLL nach ca. 15 ms. Die DW3000 laufen deshalb in einem eigenen Prozess
   (`ranging_process.py`, ohne ROS, eigener GIL), der sich auf `SCHED_FIFO` mit `ranging_priority` (Standard 80) setzt.
   Damit läuft er vor Nav2, sobald ein Interrupt kommt. Einmalig erlauben:

   ```bash
   sudo groupadd -f realtime
   sudo usermod -aG realtime $USER
   echo '@realtime - rtprio 99' | sudo tee /etc/security/limits.d/realtime.conf
   # neu anmelden (bzw. Pi neu starten), dann prüfen:
   ulimit -r                                  # muss 99 zeigen
   ```

   Ohne diese Freigabe läuft der Prozess mit normaler Priorität und schreibt beim Start eine Warnung
   (`no real-time priority`). Erfolgreich: `ranging process <pid>: real-time priority 80 (SCHED_FIFO)`.
   Prüfen im Betrieb: `ps -eLo pid,tid,cls,rtprio,comm | grep -i -e FF` zeigt die Threads mit `FF 80`.

---
## Bauen und starten

```bash
cd ~/Shoprover/ros2_ws
colcon build --packages-select uwb_package
source install/setup.bash

ros2 launch uwb_package uwb.launch.py
```

Zuerst den Tag starten.

Nach dem Handshake misst der Tag reihum den Abstand zu jedem Anchor (erst Anchor 0, dann 1, dann 2, je
1 ms Pause dazwischen). Jeder Anchor bekommt dabei nur seine eigene Messung und berechnet den Abstand. Die Abstände stehen nur im
Debug-Log (etwa 30 Zeilen/s). Dafür den Node direkt starten
(`ros2 run uwb_package uwb_node --ros-args --log-level uwb_node:=debug`, Parameter dann per `-p`) oder im
Launch-File beim Node `arguments=['--ros-args', '--log-level', 'uwb_node:=debug']` ergänzen:

```
[uwb_node]: anchor 0x0002 (DW3000 1): distance to tag 0x0100: 2.97 m
```

Ist eine Messung fehlgeschlagen (z. B. Antwort zu spät), erscheint eine Warnung; die nächste Runde misst neu.

Alle 5 s steht im Log, wie viele Runden pro Sekunde ankommen und wie viel Reserve die Antwort der Anchors hatte:

```
[uwb_node]: 9.8 rounds/s, response slack min 12900 us of 15385 us (147 sends, 0 late)
```

Reserve (`slack`) = Zeit zwischen "Antwort fertig" und dem festen Sendezeitpunkt. `15385 us − slack min` ist,
was der Pi wirklich braucht; so weit (plus Sicherheitsabstand) lässt sich `POLL_RX_TO_RESP_TX_DLY_UUS` in
`driver/ranging.py` senken. Der Tag gibt dasselbe für seinen FINAL aus (`RESP_RX_TO_FINAL_TX_DLY_UUS`).
Beide Werte müssen in den `ranging.py` von Tag und Pi gleich sein.

Zustand ansehen:

```bash
ros2 topic echo /uwb/status
ros2 topic echo /uwb/anchors
ros2 topic echo /goal_update
```

### Topics

| Topic | Typ | Inhalt |
|---|---|---|
| `uwb/status` | `std_msgs/String` | Zustand, z. B. `anchor 0x0001: registered at tag 0x0100`, `ready: …`, `error: …` |
| `uwb/anchors` | `std_msgs/UInt16MultiArray` | Adressen der beim Tag registrierten Anchors |
| `uwb/tag_pose` | `geometry_msgs/PoseStamped` | gefilterte Position des Tags in `filter_frame` (`odom`), jede Runde (10–20 Hz), für den Following Server (siehe unten) |
| `goal_update` | `geometry_msgs/PoseStamped` | Position des Tags im festen Frame `goal_frame` (Standard `map`): jede gemessene Position wird sofort per TF mit der aktuellen Pose des Fahrzeugs nach `filter_frame` (`odom`) umgerechnet, dort mit einem durchlaufenden Kalman-Filter geglättet und für das Ziel nach `goal_frame` umgerechnet; gesendet wird höchstens alle `publish_period` (1 s) und nur, wenn sich der Tag seit dem letzten Ziel um mindestens `goal_min_move` (0,3 m) bewegt hat; steht die Person still, kommt kein neues Ziel. Das Ziel liegt `goal_offset` (1,0 m) vor dem Tag auf der Linie Fahrzeug → Tag, nicht auf dem Tag selbst (siehe Nav2 unten). Orientierung zeigt vom Fahrzeug zum Tag. Ziel für Nav2 (siehe unten). Fehlt die Transformation, wird der Punkt verworfen und eine Warnung ausgegeben |

`uwb/status` und `uwb/anchors` behalten den letzten Wert (transient local), auch später gestartete Nodes bekommen ihn.

Note: Die Antennen-Delays sind noch nicht kalibriert (`TX_ANT_DLY`/`RX_ANT_DLY` in `driver/ranging.py`), die
Abstände haben deshalb einen konstanten Fehler.

### Parameter

| Parameter | Standard | Bedeutung |
|---|---|---|
| `anchor_addresses` | `[1, 2, 3]` (Launch-File) | Adressen der Anchors, eine pro Modul in der Reihenfolge der CSn-Pins: die erste gehört zu Modul 0 (GPIO8), die zweite zu Modul 1 (GPIO7), die dritte zu Modul 2 (GPIO16) |
| `goal_frame` | `map` | fester Frame, in dem das Ziel für Nav2 gesendet wird (globaler Frame von Nav2) |
| `goal_topic` | `goal_update` | Topic des Ziels für Nav2 |
| `publish_period` | `1.0` | mindestens so viele Sekunden zwischen zwei Zielen auf `goal_topic` (Nav2 plant ohnehin 1×/s neu); der Filter läuft dazwischen bei jeder Runde mit |
| `goal_min_move` | `0.3` | neues Ziel nur, wenn sich der Tag seit dem letzten Ziel mindestens so weit (m) bewegt hat |
| `goal_stop_distance` | `1.85` | Abstand Tag – Mitte des Rovers (m), unter dem keine neuen Ziele gesendet werden, bis der Tag wieder weiter weg ist; Front liegt 0,85 m vor der Mitte, 1,85 = Person ca. 1 m vor der Front |
| `goal_offset` | `1.0` | das Ziel für Nav2 liegt so weit (m) vor dem Tag, Richtung Fahrzeug. Der LiDAR sieht die Person, der Tag liegt in ihrem Hindernis in der Costmap, dorthin kann Nav2 nicht planen. Muss größer sein als Beinradius + halbe Footprint-Breite + Padding (ca. 0,15 + 0,31 + 0,10 m) |
| `anchor_positions` | siehe Launch-File | Position jedes Anchors (Antennenmitte) in m relativ zu `base_link` als flache Liste `[x0, y0, z0, x1, y1, z1, …]`, gleiche Reihenfolge wie `anchor_addresses`; alle Werte als Float (`0.0`, nicht `0`) |
| `odom_topic` | `/hoverboard_base_controller/odom` | Pose des Rovers in `odom` direkt aus der Odometrie statt über TF (weniger CPU: kein TF-Listener auf ganz `/tf`; bei `follow_mode` `following` gar keiner). Wird nur benutzt, wenn ihr Frame `filter_frame` ist und sie höchstens 0,5 s alt ist, sonst TF. `''` = nur TF |
| `ranging_priority` | `80` | Echtzeit-Priorität (`SCHED_FIFO`, 1–99) des Ranging-Prozesses, `0` = normale Priorität; braucht `rtprio` für den Benutzer (siehe Einrichtung, Punkt 5) |
| `anchor_offsets` | `[0.0, …]` (Launch: kalibriert) | wird zu jeder gemessenen Distanz addiert (m), ein Wert pro Anchor, gleiche Reihenfolge wie `anchor_addresses`: wahre Distanz − gemessene (Mittel über einige hundert Runden). Gleicht den festen Fehler jedes Moduls aus (Antennen-Delay, ±10 cm) |

Note: Die Höhe des Tags ist fest **1,70 m über `base_link`** (`TAG_HEIGHT` in `uwb_node.py`), sie wird nicht geschätzt
(mit gleich hohen, dicht beieinander liegenden Anchors wäre die Schätzung fast nur Rauschen). Deshalb muss z in
`anchor_positions` die **echte Höhe jedes Anchors über `base_link`** sein: der Höhenunterschied steckt in jeder Distanz.
Trägt die Person den Tag dz höher/tiefer als 1,70 m, erscheint er etwa H·dz/r zu nah/weit (H = Höhenunterschied
Tag – Anchors, r = waagrechter Abstand; z. B. H = 1,2 m, dz = 0,2 m: 12 cm bei 2 m, 6 cm bei 4 m). `base_link` liegt
in der Radachsenmitte, ca. 9 cm über dem Boden.

Note: Die Position wird per Least Squares über alle Distanzen bestimmt (Startwert linear). Passt danach eine Distanz
um mehr als 0,25 m nicht (`MAX_RESIDUAL`, z. B. NLOS: Signal durch einen Körper oder reflektiert), wird die ganze
Runde verworfen (Anzahl in der Statistik-Zeile alle 5 s: `rounds dropped (residual)`). Mit nur 3 Anchors erkennt das
zuverlässig nur Fehler am hinteren Anchor (ab ca. 0,3–0,4 m); Fehler an einem der beiden vorderen rechnet der Fit
großteils in die Position (erst ab ca. 0,8–1 m erkannt). Gegen solche Sprünge hilft danach das Gate des Kalman-Filters,
richtig erkennen ließe sich NLOS erst mit einem 4. Anchor. Eine Runde, in der ein Anchor ausfällt, wird ganz
verworfen und nie mit Werten der nächsten Runde gemischt.

Note: Filterkette pro Runde:
1. **Hampel-Filter pro Anchor** auf den Distanzen (nach `anchor_offsets`): Median der letzten 7 Werte; weicht eine
   Distanz um mehr als 3 × Streuung (MAD) und mindestens 0,15 m davon ab, wird sie durch den Median ersetzt. Einzelne
   Sprünge (Reflexion, Signal kurz verdeckt) erreichen die Trilateration so nicht, egal an welchem Anchor; normale
   Werte gehen unverzögert durch. Hilft vor allem, wenn die Person steht (Simulation: größter Fehler bei Reflexionen
   über 1–3 Runden 0,25 m statt bis 1,1 m); beim Gehen ist die Streuung im Fenster größer, er greift dann seltener.
   Statistik-Zeile: `distances replaced (hampel)`.
2. Least Squares + Restfehler-Check (siehe oben).
3. **Kalman-Filter mit Geschwindigkeitsmodell** im festen Frame: folgt einer gehenden Person ohne nachzuhinken
   (Simulation 1,4 m/s: 0,10 m statt 0,19 m mittlerer Fehler). Punkte weiter als 1 m + 2 m/s × Zeit seit dem letzten
   Punkt von der vorhergesagten Position werden verworfen (Gate); nach 10 verworfenen Punkten in Folge oder 1 s ohne
   gültigen Punkt startet der Filter neu.

Kalibrieren der `anchor_offsets`: Node mit `--ros-args --log-level uwb_node:=debug` starten, Tag ruhig an einer
bekannten Stelle halten, einige hundert Runden loggen (`distance to tag ...`, Rohwerte ohne Offset), pro Anchor den
Mittelwert bilden und `wahre Distanz − Mittelwert` eintragen. Am besten an 2–3 Stellen (z. B. 1 m, 3 m) messen und mitteln.

Note: Mit `--ros-args --log-level uwb_node:=debug` schreibt der Node pro Runde eine Zeile, wo er den Tag sieht:

```
tag base_link (2.00, 0.35) = 2.03 m at +10 deg | odom: tag (5.12, 1.40), filtered (5.08, 1.37), rover (3.10, 1.02) | distances 1.52, 1.95, 2.48 m
```

`base_link`: x nach vorne, y nach links, Winkel positiv = links. `odom` (`filter_frame`): Tag ungefiltert, nach dem
Kalman-Filter (das geht an den Following Server / als Ziel an Nav2) und Position des Rovers. `distances`: nach
`anchor_offsets` und Hampel-Filter, in der Reihenfolge von `anchor_addresses`. Verworfene Runden:
`round dropped (residual / no solution)`.

Note: Der Tag muss auf genau so viele Anchors warten, wie `anchor_addresses` Einträge hat.

Note: Mit nur einem angeschlossenen Modul `anchor_addresses: [1]` im Launch-File setzen (und den Tag auf
einen Anchor einstellen). Sonst bricht der Node ab, weil Modul 1 (GPIO7) nicht antwortet.

---
## Testprogramme ohne ROS

Nach `colcon build` und `source install/setup.bash`, stoppen mit `Strg+C`:

```bash
python3 -m uwb_package.examples.ex_02a_simple_rx            # empfängt, Gegenseite muss senden
python3 -m uwb_package.examples.ex_01a_simple_tx            # sendet, Gegenseite muss empfangen
python3 -m uwb_package.examples.ex_05b_ds_twr_responder     # Responder, Gegenseite: Initiator
python3 -m uwb_package.examples.ex_05a_ds_twr_initiator     # Initiator, Gegenseite: Responder
```

---
## Nav2: dem Tag folgen

Der Node startet die Navigation selbst: Mit dem ersten Ziel schickt er ein `NavigateToPose` an Nav2, mit dem
Behavior Tree [`behavior_trees/follow_tag.xml`](behavior_trees/follow_tag.xml) aus diesem Paket (Feld
`behavior_tree` im Goal, an der Nav2-Konfiguration muss nichts geändert werden). Danach sendet er jedes neue Ziel
auf `goal_update`. Darauf hört der `GoalUpdater` im Behavior Tree: Er ersetzt das Ziel der laufenden Navigation
durch den neuesten Punkt, ohne die Navigation neu zu starten.

`follow_tag.xml` ist eine angepasste Kopie von Nav2s `follow_point.xml`
(`/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/`):

| | `follow_point.xml` (Nav2) | `follow_tag.xml` (hier) |
|---|---|---|
| Neu planen | 1×/s | 1×/s |
| Ziel | Punkt selbst | `goal_offset` (1,0 m) vor dem Tag, im freien Raum |
| Abstand Mitte Rover – Tag | 1,0 m (`TruncatePath`, Front 0,15 m vor der Person) | 1,6 m = `goal_offset` 1,0 + `TruncatePath` 0,6 (Front ca. 0,75 m vor der Person, Rover 1,70 m lang) |
| Planung oder Controller schlägt fehl (Ziel unerreichbar, Kollision voraus, …) | Navigation bricht ab | Rover hält an, beide Costmaps werden **außerhalb** eines 3 m × 3 m Quadrats um den Rover geleert (`ClearCostmapExceptRegion`), 1 s warten, dann neu planen zum **neuesten** Ziel (`RecoveryNode`); nie den alten Pfad zu einem verlassenen Punkt weiterfahren |
| Ende des Pfads erreicht (Rover nah genug am Tag) | `FollowPath` startet sofort neu, Schleife (`Reached the goal!` viele Male pro Sekunde) | 1 s warten, dann mit dem neuesten Pfad weiter (`Wait`) |

Abstand ändern: `distance` bei `TruncatePath` in `follow_tag.xml`, danach `colcon build`. `goal_offset` nicht
kleiner als ca. 0,6 m machen, sonst liegt das Ziel wieder im Hindernis der Person.

Warum das Ziel vor dem Tag liegt: Der LiDAR sieht die Person, die den Tag trägt. Ihre Beine sind in der Costmap
ein Hindernis, darum liegen die vom Footprint gesperrten Zellen (halbe Breite + Padding). Ein Ziel auf dem Tag liegt
also mitten in einem Hindernis, die Planung scheitert (Toleranz des Planers nur 0,5 m) und die Recovery läuft
ständig. Die Person bleibt absichtlich ein Hindernis: Controller und Collision Monitor bremsen weiter vor ihr, auch
wenn die UWB-Position einmal danebenliegt.

Warum die Recovery nicht mehr die ganze Costmap leert: Dabei verschwanden auch echte Hindernisse direkt am Rover,
die der LiDAR gerade nicht sieht (tote Winkel). Jetzt bleibt alles im Quadrat von 3 m um die Mitte des Rovers
(`reset_distance`) erhalten; weiter entfernte, veraltete Hindernisse (z. B. Leute, die verdeckt weitergegangen
sind) werden gelöscht.

Jedes neue Ziel geht auf zwei Wegen an Nav2: auf `goal_update` (für den `GoalUpdater`) und als neues
`NavigateToPose`-Goal, das `bt_navigator` in die laufende Navigation übernimmt (Preemption, das alte Goal endet
dabei als `aborted`). Funktioniert einer der Wege nicht, greift der andere. Das Goal bekommt einen Zeitstempel
1 ms vor dem `goal_update`: Der `GoalUpdater` nimmt nur Ziele, die neuer sind als das Goal, sonst meldet er
bei jedem Durchlauf `The timestamp of the received goal ... is older than the current goal`.
Im Log: `new goal for the navigation: tag at (…)`.

Bricht Nav2 die Navigation ab oder lehnt sie ab, startet der Node sie mit dem nächsten Ziel neu (frühestens
nach 2 s). Beim Beenden des Nodes (`Strg+C`) bricht er die Navigation ab, der Rover bleibt stehen.

Voraussetzungen:

1. Nav2 mit AMCL und Karte läuft (`start.sh`).
2. Die Startpose ist gesetzt (RViz: „2D Pose Estimate“), damit die TF `map` -> `base_link` existiert. Sonst
   verwirft der Node die Punkte (`no transform base_link -> map`).

Im Log:

```
[uwb_node]: starting navigation to the tag (2.10, 0.40) in map
[uwb_node]: navigation started (follow_tag.xml)
```

Prüfen: `ros2 topic info /goal_update -v` muss einen Subscriber (`bt_navigator`) zeigen.

| Parameter | Standard | Bedeutung |
|---|---|---|
| `start_navigation` | `true` | Navigation selbst starten; `false`: nur auf `goal_update` senden |
| `navigation_bt` | leer | anderer Behavior Tree statt `follow_tag.xml` (absoluter Pfad) |
| `follow_mode` | `navigate` | `navigate`: nur `NavigateToPose`; `following`: nur Following Server; `hybrid`: Following Server, Planer bei Hindernis (siehe unten). Im Launch-File über `follow_mode:=…` |
| `filter_frame` | `odom` | Frame des Kalman-Filters und von `uwb/tag_pose` (glatt; `map` springt bei AMCL-Korrekturen) |
| `tag_pose_topic` | `uwb/tag_pose` | Topic für den Following Server |
| `costmap_topic` | `/global_costmap/costmap` | Costmap für die Prüfung, ob der Weg zum Tag frei ist (`hybrid`) |
| `tag_clearance` | `0.8` | m vor dem Tag, die nicht als Hindernis zählen (die Person selbst: Beine + Inflation) |
| `free_time` | `1.5` | s, die der Weg frei sein muss, bevor wieder der Following Server fährt |
| `stuck_time` | `3.0` | s ohne Bewegung (< 0,1 m), während der Tag weiter als `follow_distance` + 0,5 m weg ist → Planer |
| `follow_distance` | `1.7` | m, = `desired_distance` in `config/following.yaml` |

### Following Server (`follow_mode` `following` / `hybrid`)

```bash
ros2 launch uwb_package uwb.launch.py follow_mode:=hybrid
```

Startet zusätzlich Nav2s Following Server (`opennav_following`, Parameter in
[`config/following.yaml`](config/following.yaml)) mit eigenem Lifecycle-Manager. Der Node schickt ihm ein
`FollowObject`-Goal mit `pose_topic = /uwb/tag_pose`; der Server regelt direkt auf `desired_distance` (1,7 m ab
Rover-Mitte) vor dem Tag, ohne Planer und ohne neu zu planen: kaum Verzögerung. Sein `cmd_vel` geht in dieselbe Kette
wie das des Controllers (`cmd_vel_nav` → `velocity_smoother` → `collision_monitor` → `cmd_vel`), der Collision
Monitor bremst also auch hier.

`hybrid` schaltet um:

| Zustand | fährt | Wechsel |
|---|---|---|
| folgen | Following Server | → Planer, wenn die Linie Rover → Tag in der Costmap ein Hindernis kreuzt (die letzten `tag_clearance` m zählen nicht), der Server aufgibt (`FAILED_TO_CONTROL`) oder der Rover festhängt (`stuck_time`) |
| Planer | `NavigateToPose` + `follow_tag.xml` (wie `navigate`) | → folgen, wenn die Linie `free_time` lang frei ist |

Es fährt immer nur einer von beiden: der andere wird erst abgebrochen, der neue startet, sobald der alte beendet ist.
Verliert der Server den Tag (`FAILED_TO_DETECT_OBJECT`), startet der Node ihn nach 2 s neu.

Vorher auf dem Pi prüfen:

```bash
ros2 interface show nav2_msgs/action/FollowObject   # Action vorhanden? Sonst Nav2 zu alt: apt upgrade
ros2 pkg executables opennav_following              # Name des Programms; weicht er von opennav_following ab:
                                                    #   ... follow_mode:=hybrid following_executable:=<name>
ros2 topic info /cmd_vel_nav                        # Eingang des velocity_smoother; sonst following_cmd_vel:=<topic>
```

Note: Der Following Server hat keine eigene Kollisionsprüfung (`controller.use_collision_detection` muss `false`
sein, sonst startet er nicht). Vor Hindernissen bremst der Collision Monitor; `hybrid` schaltet bei blockiertem Weg auf
den Planer.

Note: `goal_frame` muss der globale Frame von Nav2 sein (`map`, siehe `global_frame` in der Nav2-Konfiguration).

