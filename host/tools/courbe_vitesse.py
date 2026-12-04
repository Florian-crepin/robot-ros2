#! /usr/bin/python3
#
# Courbe de vitesse en boucle fermée du robot
#
# Le STM32 publie toutes les 20 ms sur /sensor/vitesse_roues (geometry_msgs/Vector3) :
#   x = consigne roue gauche
#   y = vitesse mesurée roue gauche
#   z = vitesse mesurée roue droite
# (unités encodeur par période de 5 ms)
#
# Ce script enregistre pendant DUREE secondes, sauvegarde un CSV et trace la courbe.
#
# Usage (robot connecté, agent micro-ROS lancé, ROS 2 sourcé) :
#   python3 courbe_vitesse.py            # 10 s par défaut
#   python3 courbe_vitesse.py 15         # 15 s
# Pendant l'enregistrement : mode manuel, puis "avant", puis "stop"
# (un échelon de consigne puis un retour à 0 -> réponse indicielle).

import sys
import csv
import time

import rclpy
from geometry_msgs.msg import Vector3
import matplotlib.pyplot as plt

DUREE = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
FICHIER_CSV = 'courbe_vitesse.csv'
FICHIER_PNG = 'courbe_vitesse.png'


def main():
    rclpy.init()
    node = rclpy.create_node('courbe_vitesse')

    t, consigne, vit_g, vit_d = [], [], [], []
    t0 = [None]

    def callback(msg):
        maintenant = time.monotonic()
        if t0[0] is None:
            t0[0] = maintenant
        t.append(maintenant - t0[0])
        consigne.append(msg.x)
        vit_g.append(msg.y)
        vit_d.append(msg.z)

    node.create_subscription(Vector3, '/sensor/vitesse_roues', callback, 10)

    print('Enregistrement pendant %.0f s : passez en mode manuel, "avant" puis "stop"...' % DUREE)
    fin = time.monotonic() + DUREE
    while rclpy.ok() and time.monotonic() < fin:
        rclpy.spin_once(node, timeout_sec=0.05)

    node.destroy_node()
    rclpy.shutdown()

    if not t:
        print('Aucune donnée reçue sur /sensor/vitesse_roues (agent lancé ? COURBE_VITESSE = 1 ?)')
        return

    with open(FICHIER_CSV, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'consigne', 'vitesse_gauche', 'vitesse_droite'])
        w.writerows(zip(t, consigne, vit_g, vit_d))
    print('%d points -> %s' % (len(t), FICHIER_CSV))

    plt.figure(figsize=(10, 5))
    plt.step(t, consigne, where='post', label='Consigne', linewidth=2, color='black')
    plt.plot(t, vit_g, label='Vitesse mesurée gauche')
    plt.plot(t, vit_d, label='Vitesse mesurée droite')
    plt.xlabel('Temps (s)')
    plt.ylabel('Vitesse (incréments encodeur / 5 ms)')
    plt.title('Asservissement de vitesse en boucle fermée')
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(FICHIER_PNG, dpi=150)
    print('Courbe -> %s' % FICHIER_PNG)
    plt.show()


if __name__ == '__main__':
    main()
