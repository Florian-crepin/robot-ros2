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
| `/camera/barycentre_position` | `geometry_msgs/Point` | tsi → STM32 | utilisé par le mode tracking |
| `/command/mode` | `std_msgs/Int32` | IHM → STM32 | 1 manuel, 2 aléatoire, 3 tracking |
| `/command/move` | `std_msgs/String` | IHM → STM32 | `avant`, `arriere`, `gauche`, `droite`, `stop` |
| `/command/speed` | `std_msgs/Int32` | IHM → STM32 | vitesse nominale (curseur, 0 à 1500, 500 par défaut) |
| `/sensor/dist_back` | `std_msgs/Int32` | STM32 → IHM | VL53L0X en mm (toutes les 100 ms) |
| `/sensor/ir0`, `/sensor/ir1` | `std_msgs/Int32` | STM32 → IHM | IR, valeur ADC brute (toutes les 100 ms) |
| `/sensor/vitesse_roues` | `geometry_msgs/Vector3` | STM32 → PC | courbe de vitesse (toutes les 20 ms) : x = consigne gauche, y = vitesse gauche, z = vitesse droite |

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

## Courbe de vitesse en boucle fermée

Robot connecté et agent micro-ROS lancé, sur le PC :
```bash
python3 host/tools/courbe_vitesse.py 10     # enregistre 10 s
```
Pendant l'enregistrement, dans l'IHM : mode manuel, « avant », puis « stop ».
Le script écrit `courbe_vitesse.csv` et `courbe_vitesse.png` puis affiche la courbe.
En direct : `ros2 run rqt_plot rqt_plot /sensor/vitesse_roues/x /sensor/vitesse_roues/y /sensor/vitesse_roues/z`.

Pour ne plus publier la courbe (moins de trafic sur l'UART) : `#define COURBE_VITESSE 0` dans `main.c`.

## Mettre à jour une machine

```bash
git pull
./start.sh          # dans host/ ou rpi/ : recompile puis relance
```
Les dossiers `build/`, `install/`, `log/` et `Debug/` sont générés à la compilation et ne sont pas versionnés.
