"""
Simulation du véhicule en boucle fermée (véhicule + PID).

À chaque pas de temps :
    1. le PID compare la consigne à la vitesse mesurée et calcule une force ;
    2. le véhicule avance d'un pas d'Euler avec cette force.
"""

import numpy as np

from vehicule import acceleration, pas_euler


def simuler_regulation(params, pid, consigne, duree, dt,
                       vitesse_initiale=0.0, pente=0.0, vitesse_vent=0.0):
    """
    Simule le véhicule régulé par le PID vers une consigne constante (m/s).

    Renvoie trois tableaux numpy : instants (s), vitesses (m/s), forces moteur (N).
    """
    nombre_pas = int(round(duree / dt))
    temps = np.linspace(0.0, nombre_pas * dt, nombre_pas + 1)
    vitesses = np.zeros(nombre_pas + 1)
    forces = np.zeros(nombre_pas + 1)
    vitesses[0] = vitesse_initiale

    pid.reinitialiser()
    for k in range(nombre_pas):
        forces[k] = pid.calculer(consigne, vitesses[k], dt)
        accel = acceleration(vitesses[k], forces[k], pente, vitesse_vent, params)
        vitesses[k + 1] = pas_euler(vitesses[k], accel, dt)

    forces[-1] = forces[-2]
    return temps, vitesses, forces
