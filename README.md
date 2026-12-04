# Robot mobile — ROS 2

Un seul dépôt pour les trois cibles. Chaque machine clone le dépôt et ne compile que son dossier.

| Dossier  | Machine       | Contenu |
|----------|---------------|---------|
| `host/`  | PC            | IHM PyQt5 (`pyqt_rcv_cam_ihm_ros2`) : commande du robot, capteurs, caméra classique / barycentre, position du barycentre |
| `rpi/`   | Raspberry Pi  | `tsi` : capture caméra, détection du rouge, publication de l'image et du barycentre. `cpp_send_camera` : ancien flux brut seul (ne pas lancer en même temps que `tsi`) |
| `stm32/` | Carte STM32F411 | Projet STM32CubeIDE `base_robot` : FreeRTOS + micro-ROS, moteurs, VL53L0X, IR |
| `docs/`  | —             | Asservissement (`asservissement.ods`, `BF.py`), notes de modifications |

## Topics ROS 2

| Topic | Type | Émetteur → Récepteur | Contenu |
|-------|------|----------------------|---------|
| `/camera/display_mode` | `std_msgs/Int32` | IHM → tsi | 0 = caméra classique, 1 = caméra barycentre |
| `/camera/src_frame` | `sensor_msgs/Image` | tsi → IHM | image brute (si mode 0) |
| `/camera/barycentre_frame` | `sensor_msgs/Image` | tsi → IHM | image + barycentre dessiné (si mode 1) |
| `/camera/barycentre_position` | `geometry_msgs/Point` | tsi → IHM | (x, y) en pixels, (-1, -1) si rien |
| `/pyqt_topic_mode` | `std_msgs/Int32` | IHM → STM32 | 1 manuel, 2 aléatoire, 3 tracking |
| `/command/move` | `std_msgs/String` | IHM → STM32 | `avant`, `arriere`, `gauche`, `droite`, `stop` |
| `/sensor/dist_back` | `std_msgs/Int32` | STM32 → IHM | VL53L0X en mm |
| `/sensor/ir0`, `/sensor/ir1` | `std_msgs/Int32` | STM32 → IHM | IR, valeur ADC brute |

Le PC et le Raspberry doivent avoir le même `ROS_DOMAIN_ID`.

## Lancer

**Raspberry Pi**
```bash
cd rpi && ./start.sh
# ou : colcon build --packages-select tsi && . install/setup.bash && ros2 run tsi tsi V
```

**STM32** : ouvrir `stm32/base_robot` dans STM32CubeIDE (*File > Import > Existing Projects into Workspace*), compiler et flasher. Puis lancer l'agent :
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev <port UART1>
```
et réinitialiser la carte.

**PC (IHM)**
```bash
cd host && ./start.sh
```

## Mettre à jour une machine

```bash
git pull
./start.sh          # dans host/ ou rpi/ : recompile puis relance
```
Les dossiers `build/`, `install/`, `log/` et `Debug/` sont générés à la compilation et ne sont pas versionnés.
