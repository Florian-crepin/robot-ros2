#! /usr/bin/python3
#
# IHM finale : commande du robot + capteurs + caméra
# avec choix du flux affiché :
#   - caméra classique   : /camera/src_frame        (send_camera.cpp)
#   - caméra barycentre  : /camera/barycentre_frame (tsi / video.cpp)
# + position du barycentre : /camera/barycentre_position (geometry_msgs/Point)
#
# Le choix est envoyé à tsi (video.cpp) sur /camera/display_mode (Int32) :
# tsi ne publie alors QUE le flux demandé (0 = classique, 1 = barycentre).
#
# colcon build --packages-select pyqt_rcv_cam_ihm_ros2
# . install/setup.bash
# ros2 run pyqt_rcv_cam_ihm_ros2 rcv_cam_ihm

import sys
import signal
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, Int32
from geometry_msgs.msg import Point

from PyQt5 import QtCore
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QPixmap, QImage
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QRadioButton,
    QButtonGroup, QGraphicsScene, QGraphicsView, QGridLayout, QVBoxLayout,
    QHBoxLayout, QSlider
)

# Identifiants des deux flux vidéo
CAM_CLASSIQUE = 0
CAM_BARYCENTRE = 1

# Curseur de vitesse (consigne envoyée au STM32 sur /command/speed)
VITESSE_MIN = 0
VITESSE_MAX = 1500       # même borne que VITESSE_MAX dans main.c du STM32
VITESSE_DEFAUT = 500     # même valeur que VITESSE_NOMINALE dans main.c


########################################################################
# Thread ROS2
########################################################################
class ROS2Thread(QtCore.QThread):
    # Signaux vers le thread principal (IHM) : on ne touche jamais aux
    # widgets depuis ce thread
    image_received = QtCore.pyqtSignal(int, object)   # (id du flux, msg)
    text_received = QtCore.pyqtSignal(str)
    vl53_received = QtCore.pyqtSignal(int)
    ir0_received = QtCore.pyqtSignal(int)
    ir1_received = QtCore.pyqtSignal(int)
    bary_received = QtCore.pyqtSignal(int, int)      # (x, y) en pixels

    def __init__(self):
        super().__init__()
        rclpy.init(args=None)
        self.node = rclpy.create_node('py_ihm_final_node')

        # Publishers
        self.pub_send = self.node.create_publisher(String, 'pyqt_topic_send', 10)
        self.pub_mode = self.node.create_publisher(Int32, 'pyqt_topic_mode', 10)
        # Commande de déplacement : le STM32 attend un std_msgs/String
        self.pub_move = self.node.create_publisher(String, '/command/move', 10)
        # Vitesse réglée par le curseur : le STM32 attend un std_msgs/Int32
        self.pub_speed = self.node.create_publisher(Int32, '/command/speed', 10)

        # Choix du flux caméra envoyé à tsi : reliable + transient_local
        # --> tsi reçoit le dernier mode même s'il est lancé APRÈS l'IHM
        qos_mode = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.pub_cam_mode = self.node.create_publisher(Int32, '/camera/display_mode', qos_mode)

        # Réception texte
        self.node.create_subscription(
            String, 'pyqt_topic_rec',
            lambda msg: self.text_received.emit(msg.data), 10)

        # Capteurs publiés par le STM32 (std_msgs/Int32)
        self.node.create_subscription(
            Int32, '/sensor/dist_back',
            lambda msg: self.vl53_received.emit(msg.data), 10)
        self.node.create_subscription(
            Int32, '/sensor/ir0',
            lambda msg: self.ir0_received.emit(msg.data), 10)
        self.node.create_subscription(
            Int32, '/sensor/ir1',
            lambda msg: self.ir1_received.emit(msg.data), 10)

        # Caméras : même QoS que les émetteurs (best effort)
        qos_video = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.node.create_subscription(
            Image, '/camera/src_frame',
            lambda msg: self.image_received.emit(CAM_CLASSIQUE, msg),
            qos_video)
        self.node.create_subscription(
            Image, '/camera/barycentre_frame',
            lambda msg: self.image_received.emit(CAM_BARYCENTRE, msg),
            qos_video)

        # Position du barycentre publiée par video.cpp (même QoS best effort)
        # (-1, -1) si aucun objet rouge n'est détecté
        self.node.create_subscription(
            Point, '/camera/barycentre_position',
            lambda msg: self.bary_received.emit(int(msg.x), int(msg.y)),
            qos_video)

        self.running = True

    def publish_int(self, publisher, valeur):
        msg = Int32()
        msg.data = valeur
        publisher.publish(msg)

    def run(self):
        while rclpy.ok() and self.running:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def stop(self):
        self.running = False
        self.wait()
        self.node.destroy_node()
        rclpy.shutdown()


########################################################################
# Fenêtre principale PyQt
########################################################################
class MainWindow(QMainWindow):

    def __init__(self, parent=None):
        super(MainWindow, self).__init__(parent)

        self.setMinimumSize(800, 800)
        self.setWindowTitle("ROS2 IHM")
        self.i = 0
        self.pix_item = None
        self.bary_pos = (-1, -1)   # dernière position reçue du barycentre

        # Flux affiché + dernière image reçue de chaque flux
        self.cam_active = CAM_CLASSIQUE
        self.last_pixmap = {CAM_CLASSIQUE: None, CAM_BARYCENTRE: None}

        # --- Affichage caméra ---
        self.graphicsScene = QGraphicsScene()
        self.graphicsView = QGraphicsView()
        self.graphicsScene.setBackgroundBrush(QColor(0, 0, 0))
        self.graphicsView.setScene(self.graphicsScene)
        self.graphicsView.setAlignment(Qt.AlignCenter)
        self.txt_attente = self.graphicsScene.addText("En attente du flux vidéo...")
        self.txt_attente.setDefaultTextColor(QColor(255, 255, 255))

        # --- Choix du flux caméra ---
        self.radio_classique = QRadioButton("Caméra classique")
        self.radio_barycentre = QRadioButton("Caméra barycentre")
        self.radio_classique.setChecked(True)
        self.groupe_cam = QButtonGroup(self)
        self.groupe_cam.addButton(self.radio_classique, CAM_CLASSIQUE)
        self.groupe_cam.addButton(self.radio_barycentre, CAM_BARYCENTRE)
        self.groupe_cam.buttonClicked[int].connect(self.onChoixCamera)

        choix_cam = QHBoxLayout()
        choix_cam.addStretch()
        choix_cam.addWidget(QLabel("Affichage :"))
        choix_cam.addWidget(self.radio_classique)
        choix_cam.addWidget(self.radio_barycentre)
        choix_cam.addStretch()

        # --- Boutons de mode (colonne gauche) ---
        self.btn_send = QPushButton("SEND ROS MESSAGE")
        self.btn_manuel = QPushButton("Mode manuel")
        self.btn_alea = QPushButton("Mode aléatoire")
        self.btn_tracking = QPushButton("Mode tracking")
        for b in (self.btn_send, self.btn_manuel, self.btn_alea, self.btn_tracking):
            b.setMinimumHeight(40)

        self.btn_send.clicked.connect(self.onPushSend)
        self.btn_manuel.clicked.connect(lambda: self.onPushMode(1))
        self.btn_alea.clicked.connect(lambda: self.onPushMode(2))
        self.btn_tracking.clicked.connect(lambda: self.onPushMode(3))

        # --- Curseur de vitesse (sous les modes) ---
        # setTracking(False) : la vitesse n'est envoyée qu'au relâchement du
        # curseur (pas des dizaines de messages pendant qu'on le fait glisser)
        self.lbl_vitesse = QLabel("Vitesse : %d" % VITESSE_DEFAUT)
        self.slider_vitesse = QSlider(Qt.Horizontal)
        self.slider_vitesse.setRange(VITESSE_MIN, VITESSE_MAX)
        self.slider_vitesse.setSingleStep(50)
        self.slider_vitesse.setPageStep(100)
        self.slider_vitesse.setValue(VITESSE_DEFAUT)
        self.slider_vitesse.setTracking(False)
        self.slider_vitesse.sliderMoved.connect(
            lambda v: self.lbl_vitesse.setText("Vitesse : %d" % v))
        self.slider_vitesse.valueChanged.connect(self.onVitesse)

        modes = QVBoxLayout()
        modes.addWidget(self.btn_send)
        modes.addWidget(self.btn_manuel)
        modes.addWidget(self.btn_alea)
        modes.addWidget(self.btn_tracking)
        modes.addWidget(self.lbl_vitesse)
        modes.addWidget(self.slider_vitesse)
        modes.addStretch()

        # --- Flèches de direction + STOP au centre (colonne centrale) ---
        self.btn_haut = QPushButton("▲")
        self.btn_bas = QPushButton("▼")
        self.btn_gauche = QPushButton("◀")
        self.btn_droite = QPushButton("▶")
        self.btn_stop = QPushButton("STOP")
        self.btn_stop.setStyleSheet(
            "background-color: red; color: white; font-weight: bold;")
        for b in (self.btn_haut, self.btn_bas, self.btn_gauche,
                  self.btn_droite, self.btn_stop):
            b.setFixedSize(70, 60)

        # Texte envoyé sur /command/move
        self.btn_stop.clicked.connect(lambda: self.onPushDir("stop"))
        self.btn_haut.clicked.connect(lambda: self.onPushDir("avant"))
        self.btn_bas.clicked.connect(lambda: self.onPushDir("arriere"))
        self.btn_gauche.clicked.connect(lambda: self.onPushDir("gauche"))
        self.btn_droite.clicked.connect(lambda: self.onPushDir("droite"))

        pad = QGridLayout()
        pad.addWidget(self.btn_haut, 0, 1)
        pad.addWidget(self.btn_gauche, 1, 0)
        pad.addWidget(self.btn_stop, 1, 1)
        pad.addWidget(self.btn_droite, 1, 2)
        pad.addWidget(self.btn_bas, 2, 1)

        # --- Capteurs (colonne droite) ---
        self.lbl_vl53 = QLabel("VL53L0X : -- mm")
        self.lbl_ir0 = QLabel("IR0 : --")
        self.lbl_ir1 = QLabel("IR1 : --")
        self.lbl_bary = QLabel("Barycentre : --")

        capteurs = QVBoxLayout()
        capteurs.addWidget(self.lbl_vl53)
        capteurs.addWidget(self.lbl_ir0)
        capteurs.addWidget(self.lbl_ir1)
        capteurs.addWidget(self.lbl_bary)
        capteurs.addStretch()

        # --- Bas de fenêtre : modes | pad (STOP au centre) | capteurs ---
        # Les deux colonnes latérales ont le même poids pour que le pad
        # reste centré horizontalement
        bas = QHBoxLayout()
        bas.addLayout(modes, stretch=1)
        bas.addLayout(pad, stretch=0)
        bas.addLayout(capteurs, stretch=1)

        # --- Disposition générale ---
        widget = QWidget()
        self.setCentralWidget(widget)
        vb = QVBoxLayout(widget)
        vb.addWidget(self.graphicsView, stretch=1)
        vb.addLayout(choix_cam)
        vb.addLayout(bas)

        # --- Lancer ROS2 dans un thread ---
        self.ros_thread = ROS2Thread()
        self.ros_thread.image_received.connect(self.img_callback)
        self.ros_thread.text_received.connect(
            lambda txt: print('I heard: "%s"' % txt))
        self.ros_thread.vl53_received.connect(
            lambda v: self.lbl_vl53.setText("VL53L0X : %d mm" % v))
        self.ros_thread.ir0_received.connect(
            lambda v: self.lbl_ir0.setText("IR0 : %d" % v))
        self.ros_thread.ir1_received.connect(
            lambda v: self.lbl_ir1.setText("IR1 : %d" % v))
        self.ros_thread.bary_received.connect(self.bary_callback)
        self.ros_thread.start()

        # Mode caméra initial envoyé à tsi (caméra classique)
        self.ros_thread.publish_int(self.ros_thread.pub_cam_mode, self.cam_active)
        # Vitesse initiale envoyée au STM32
        self.ros_thread.publish_int(self.ros_thread.pub_speed, VITESSE_DEFAUT)

    def closeEvent(self, event):
        if self.ros_thread.isRunning():
            self.ros_thread.stop()
        event.accept()

    ####################################################################
    def onPushSend(self):
        msg = String()
        msg.data = 'Hello World: %d' % self.i
        self.ros_thread.pub_send.publish(msg)
        print('Publishing: "%s"' % msg.data)
        self.i += 1

    def onPushMode(self, valeur):
        self.ros_thread.publish_int(self.ros_thread.pub_mode, valeur)
        print('Mode: "%d"' % valeur)

    def onPushDir(self, direction):
        msg = String()
        msg.data = direction
        self.ros_thread.pub_move.publish(msg)
        print('Move: "%s"' % direction)

    def onVitesse(self, valeur):
        self.lbl_vitesse.setText("Vitesse : %d" % valeur)
        self.ros_thread.publish_int(self.ros_thread.pub_speed, valeur)
        print('Vitesse : %d' % valeur)

    def onChoixCamera(self, cam_id):
        # Changement de flux : on affiche tout de suite la dernière image
        # connue de ce flux (si on en a déjà reçu une)
        self.cam_active = cam_id
        # Demande à tsi de n'envoyer que ce flux
        self.ros_thread.publish_int(self.ros_thread.pub_cam_mode, cam_id)
        print('Caméra : %s' % ("classique" if cam_id == CAM_CLASSIQUE else "barycentre"))
        self.afficher(self.last_pixmap[cam_id])

    def bary_callback(self, x, y):
        # Mémorisé pour pouvoir s'en servir ailleurs (ex. mode tracking)
        self.bary_pos = (x, y)
        if x < 0 or y < 0:
            self.lbl_bary.setText("Barycentre : aucun objet")
        else:
            self.lbl_bary.setText("Barycentre : x=%d  y=%d" % (x, y))

    ####################################################################
    def img_callback(self, cam_id, img):
        try:
            if img.encoding != 'bgr8':
                print('Encodage non géré : %s' % img.encoding)
                return

            # Conversion ROS2 --> QImage (copy : l'image ne dépend plus du buffer ROS)
            image = QImage(bytes(img.data), img.width, img.height, img.step,
                           QImage.Format_BGR888).copy()
            pixmap = QPixmap.fromImage(image)
            self.last_pixmap[cam_id] = pixmap

            # On n'affiche que le flux sélectionné
            if cam_id == self.cam_active:
                self.afficher(pixmap)

        except Exception as e:
            print(f"[Erreur conversion image] {e}")

    def afficher(self, pixmap):
        if pixmap is None:
            # Aucune image reçue sur ce flux : écran noir + message
            if self.pix_item is not None:
                self.pix_item.setVisible(False)
            self.txt_attente.setVisible(True)
            return

        self.txt_attente.setVisible(False)
        if self.pix_item is None:
            self.pix_item = self.graphicsScene.addPixmap(pixmap)
        else:
            self.pix_item.setPixmap(pixmap)
            self.pix_item.setVisible(True)
        self.graphicsScene.setSceneRect(self.pix_item.boundingRect())


########################################################################
def main(args=None):
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()

    # Ctrl+C dans le terminal --> fermeture propre de la fenêtre (closeEvent)
    signal.signal(signal.SIGINT, lambda *_: QTimer.singleShot(0, window.close))
    # Timer vide : laisse Python traiter le SIGINT pendant la boucle Qt
    keepalive = QTimer()
    keepalive.timeout.connect(lambda: None)
    keepalive.start(200)

    sys.exit(app.exec_())


########################################################################
if __name__ == '__main__':
    main()
########################################################################
