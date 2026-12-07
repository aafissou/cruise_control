"""
Scénarios de test et simulation en boucle fermée (véhicule + PID).

Un scénario décrit l'évolution dans le temps de la consigne, de la pente
et du vent (exigence F4). À chaque pas de temps :
    1. le PID compare la consigne à la vitesse mesurée et calcule une force ;
    2. cette force n'est appliquée qu'après le retard du moteur (file d'attente) ;
    3. le véhicule avance d'un pas d'Euler avec la force appliquée.
"""

from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from vehicule import acceleration, force_aero, force_pente, force_roulement, pas_euler

KMH_VERS_MS = 1 / 3.6


def constante(valeur):
    """Renvoie une fonction du temps qui vaut toujours `valeur`."""
    return lambda t: valeur


def echelon(instant, avant, apres):
    """Renvoie une fonction du temps qui passe de `avant` à `apres` à `instant` (s)."""
    return lambda t: avant if t < instant else apres


@dataclass
class Scenario:
    """Conditions d'un essai. Les vitesses sont en m/s, la pente en fraction."""
    nom: str
    duree: float
    vitesse_initiale: float
    consigne: Callable[[float], float]
    pente: Callable[[float], float] = constante(0.0)
    vent: Callable[[float], float] = constante(0.0)
    instant_evenement: float = 0.0   # instant où la perturbation ou la consigne change


# ---------------------------------------------------------------------------
# Les 4 scénarios du cahier des charges (F4)
# ---------------------------------------------------------------------------

INSTANT_EVENEMENT_S = 10.0
VITESSE_CROISIERE = 90 * KMH_VERS_MS

DEMARRAGE = Scenario(
    nom="Démarrage de 0 à 90 km/h",
    duree=60.0,
    vitesse_initiale=0.0,
    consigne=constante(VITESSE_CROISIERE),
)

MONTEE = Scenario(
    nom="Montée de 5 % à 90 km/h",
    duree=90.0,
    vitesse_initiale=VITESSE_CROISIERE,
    consigne=constante(VITESSE_CROISIERE),
    pente=echelon(INSTANT_EVENEMENT_S, 0.0, 0.05),
    instant_evenement=INSTANT_EVENEMENT_S,
)

CHANGEMENT_CONSIGNE = Scenario(
    nom="Consigne de 90 à 110 km/h",
    duree=60.0,
    vitesse_initiale=VITESSE_CROISIERE,
    consigne=echelon(INSTANT_EVENEMENT_S, VITESSE_CROISIERE, 110 * KMH_VERS_MS),
    instant_evenement=INSTANT_EVENEMENT_S,
)

VENT_DE_FACE = Scenario(
    nom="Vent de face de 50 km/h à 90 km/h",
    duree=90.0,
    vitesse_initiale=VITESSE_CROISIERE,
    consigne=constante(VITESSE_CROISIERE),
    vent=echelon(INSTANT_EVENEMENT_S, 0.0, 50 * KMH_VERS_MS),
    instant_evenement=INSTANT_EVENEMENT_S,
)

TOUS_LES_SCENARIOS = [DEMARRAGE, MONTEE, CHANGEMENT_CONSIGNE, VENT_DE_FACE]


# ---------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------

def force_equilibre(vitesse, pente, vitesse_vent, params):
    """Force moteur qui maintient exactement la vitesse donnée (somme des résistances)."""
    return (force_aero(vitesse, vitesse_vent, params)
            + force_roulement(vitesse, pente, params)
            + force_pente(pente, params))


def simuler_regulation(params, pid, scenario, dt):
    """
    Simule le véhicule régulé par le PID pendant le scénario.

    Si la voiture part lancée, le PID est d'abord placé en régime établi
    (comme si le régulateur tenait déjà la vitesse depuis longtemps).

    Renvoie quatre tableaux numpy : instants (s), vitesses (m/s),
    consignes (m/s) et forces moteur réellement appliquées (N).
    """
    nombre_pas = int(round(scenario.duree / dt))
    temps = np.linspace(0.0, nombre_pas * dt, nombre_pas + 1)
    vitesses = np.zeros(nombre_pas + 1)
    consignes = np.array([scenario.consigne(t) for t in temps])
    forces = np.zeros(nombre_pas + 1)
    vitesses[0] = scenario.vitesse_initiale

    pid.reinitialiser()
    force_initiale = 0.0
    if scenario.vitesse_initiale > 0:
        force_initiale = force_equilibre(scenario.vitesse_initiale, scenario.pente(0.0),
                                         scenario.vent(0.0), params)
        pid.demarrer_en_regime_etabli(force_initiale, scenario.vitesse_initiale)

    # Retard moteur : une force commandée maintenant n'agit que `retard` secondes plus tard.
    nombre_pas_retard = int(round(params["retard_moteur_s"] / dt))
    commandes_en_attente = deque([force_initiale] * nombre_pas_retard)

    for k in range(nombre_pas):
        t = temps[k]
        commandes_en_attente.append(pid.calculer(consignes[k], vitesses[k], dt))
        forces[k] = commandes_en_attente.popleft()
        accel = acceleration(vitesses[k], forces[k], scenario.pente(t), scenario.vent(t), params)
        vitesses[k + 1] = pas_euler(vitesses[k], accel, dt)

    forces[-1] = forces[-2]
    return temps, vitesses, consignes, forces
