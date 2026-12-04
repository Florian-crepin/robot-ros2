#!/usr/bin/python
#jupyter-qtconsole

import numpy as np
import matplotlib.pyplot as plt
from control import *

#=================================================
# CARACTERISTIQUES DU 1er ORDRE IDENTIFIE

G=3000			#### A MODIFIER ##################
tau=45e-3		#### A MODIFIER ##################
#=================================================
# SYSTEME A ASSERVIR ( EN BOUCLE OUVERTE )
FTBO=tf(G,[tau,1]) 

print(FTBO)

t,y=step_response(FTBO)
plt.plot(t,y)
plt.grid()
plt.xlabel('t')
plt.ylabel('FTBO(t)')
plt.show()
#=================================================
# CORRECTEUR PI
ti = 0.1*tau
Kpi = 0.003      #### A MODIFIER ##################

CORR = Kpi*tf([ti, 1],[ti, 0])
print(CORR)

# Réponse fréquentielle
omega = np.logspace(-2, 3, 10000)  # pulsations en rad/s
mag, phase, omega = CORR.frequency_response(omega)

# Conversions
freq = omega / (2 * np.pi)          # Hz
mag_db = 20 * np.log10(mag)         # dB
phase_deg = phase * 180 / np.pi     # degrés

# --- Plot ---
plt.figure()

# Module
plt.subplot(2, 1, 1)
plt.semilogx(freq, mag_db)
plt.ylabel("Gain (dB)")
plt.grid(True, which="both")

# Phase
plt.subplot(2, 1, 2)
plt.semilogx(freq, phase_deg)
plt.ylabel("Phase (°)")
plt.xlabel("Fréquence (Hz)")
plt.grid(True, which="both")

plt.tight_layout()
plt.show()

#=================================================
# ASSOCIATION CORRECTEUR PI + SYSTEME A ASSERVIR
FTBO_CORR=CORR*FTBO
gm, pm, wg , wp = margin(FTBO_CORR)

# Réponse fréquentielle

omega = np.logspace(-2, 3, 10000)  # pulsations en rad/s
mag, phase, omega = FTBO_CORR.frequency_response(omega)

# Conversions
freq = omega / (2 * np.pi)          # Hz
mag_db = 20 * np.log10(mag)         # dB
phase_deg = phase * 180 / np.pi     # degrés

# --- Plot ---
plt.figure()

# Module
plt.subplot(2, 1, 1)
plt.semilogx(freq, mag_db)
plt.ylabel("Gain (dB)")
plt.grid(True, which="both")

# Phase
plt.subplot(2, 1, 2)
plt.semilogx(freq, phase_deg)
plt.ylabel("Phase (°)")
plt.xlabel("Fréquence (Hz)")
plt.grid(True, which="both")

plt.tight_layout()
plt.show()
#=================================================
# SYSTEME CORRIGE EN BOUCLE FERMEE

FTBF= (CORR*FTBO)/(1+CORR*FTBO)

t,y=step_response(FTBF)

plt.plot(t,y)
plt.grid()
plt.xlabel('t')
plt.ylabel('FTBO(t)')
plt.show()
#=================================================
