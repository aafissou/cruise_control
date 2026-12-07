"""
Modèle physique du véhicule.

Équation du mouvement (exigence F1 du cahier des charges) :
    m * dv/dt = F_moteur - F_aero - F_roulement - F_pente

Toutes les grandeurs sont en unités SI (m, s, kg, N, m/s).
"""

import json
import math

import numpy as np


def charger_config(chemin_fichier):
    """Lit le fichier JSON des paramètres du véhicule et renvoie un dictionnaire."""
    with open(chemin_fichier, encoding="utf-8") as fichier:
        return json.load(fichier)


def force_aero(vitesse, vitesse_vent, params):
    """
    Force de traînée aérodynamique (N) qui freine le véhicule.

    F_aero = 0.5 * rho * Cd * A * v_rel²
    avec v_rel = vitesse + vitesse_vent (vent de face compté positif).
    """
    rho = params["masse_volumique_air_kg_m3"]
    cd = params["coefficient_trainee_Cd"]
    surface = params["surface_frontale_m2"]

    vitesse_relative = vitesse + vitesse_vent

    return 0.5 * rho * cd * surface * vitesse_relative ** 2


def force_pente(pente, params):
    """
    Composante du poids le long de la route (N).

    F_pente = m * g * sin(theta), avec theta = arctan(pente).
    La pente est une fraction : 5 % -> 0.05.
    Positive en montée (freine), négative en descente (pousse).
    """
    masse = params["masse_kg"]
    gravite = params["gravite_m_s2"]

    angle = math.atan(pente)

    return masse * gravite * math.sin(angle)


def force_roulement(vitesse, pente, params):
    """
    Résistance au roulement des pneus (N).

    F_roulement = Crr * m * g * cos(theta), avec theta = arctan(pente).
    Elle n'existe que si la voiture avance : à l'arrêt, elle vaut 0,
    sinon elle ferait reculer une voiture immobile.
    """
    if vitesse <= 0.0:
        return 0.0

    crr = params["coefficient_roulement_Crr"]
    masse = params["masse_kg"]
    gravite = params["gravite_m_s2"]

    angle = math.atan(pente)

    return crr * masse * gravite * math.cos(angle)


def acceleration(vitesse, force_moteur, pente, vitesse_vent, params):
    """
    Accélération du véhicule (m/s²), tirée du bilan des forces (exigence F1) :

    m * dv/dt = F_moteur - F_aero - F_roulement - F_pente
    """
    forces_resistantes = (force_aero(vitesse, vitesse_vent, params)
                          + force_roulement(vitesse, pente, params)
                          + force_pente(pente, params))

    force_totale = force_moteur - forces_resistantes

    return force_totale / params["masse_kg"]


def pas_euler(vitesse, accel, dt):
    """
    Un pas d'intégration d'Euler explicite : v(k+1) = v(k) + dt * a(k).

    La vitesse est bornée à 0 : on simule une voiture qui avance,
    elle ne part pas en marche arrière.
    """
    nouvelle_vitesse = vitesse + dt * accel

    return max(nouvelle_vitesse, 0.0)


def simuler(params, force_moteur, duree, dt,
            pente=0.0, vitesse_vent=0.0, vitesse_initiale=0.0):
    """
    Simule le véhicule en boucle ouverte (force moteur constante, sans régulation).

    Renvoie deux tableaux numpy : les instants (s) et les vitesses (m/s).
    """
    nombre_pas = int(round(duree / dt))
    temps = np.linspace(0.0, nombre_pas * dt, nombre_pas + 1)
    vitesses = np.zeros(nombre_pas + 1)
    vitesses[0] = vitesse_initiale

    for k in range(nombre_pas):
        accel = acceleration(vitesses[k], force_moteur, pente, vitesse_vent, params)
        vitesses[k + 1] = pas_euler(vitesses[k], accel, dt)

    return temps, vitesses
