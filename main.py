"""
Point d'entrée du projet.

Étape 4 : les 4 scénarios du cahier des charges avec un correcteur PI.

Lancement : python main.py
"""

import matplotlib.pyplot as plt

from pid import PID
from scenarios import TOUS_LES_SCENARIOS, simuler_regulation
from vehicule import charger_config

FICHIER_CONFIG = "config_vehicule.json"
PAS_TEMPS_S = 0.01
MS_VERS_KMH = 3.6

KP, KI, KD = 800.0, 40.0, 0.0


def main():
    params = charger_config(FICHIER_CONFIG)
    correcteur = PID(KP, KI, KD, params["force_moteur_min_N"], params["force_moteur_max_N"])

    figure, axes = plt.subplots(2, 2, figsize=(12, 8))
    for axe, scenario in zip(axes.flat, TOUS_LES_SCENARIOS):
        temps, vitesses, consignes, _ = simuler_regulation(params, correcteur,
                                                           scenario, PAS_TEMPS_S)
        axe.plot(temps, vitesses * MS_VERS_KMH, label="Vitesse")
        axe.plot(temps, consignes * MS_VERS_KMH, "k--", label="Consigne")
        axe.set_title(scenario.nom)
        axe.set_xlabel("Temps (s)")
        axe.set_ylabel("Vitesse (km/h)")
        axe.grid(True)
        axe.legend()

    figure.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
