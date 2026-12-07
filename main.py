"""
Point d'entrée du projet.

Étape 3 : régulation de 0 à 90 km/h avec une force moteur limitée,
comparaison avec et sans anti-windup.

Lancement : python main.py
"""

import matplotlib.pyplot as plt

from pid import PID
from scenarios import simuler_regulation
from vehicule import charger_config

FICHIER_CONFIG = "config_vehicule.json"
CONSIGNE_KMH = 90.0
DUREE_S = 100.0
PAS_TEMPS_S = 0.01
MS_VERS_KMH = 3.6

KP, KI, KD = 800.0, 40.0, 0.0


def main():
    params = charger_config(FICHIER_CONFIG)
    limites = (params["force_moteur_min_N"], params["force_moteur_max_N"])

    for anti_windup in (False, True):
        correcteur = PID(KP, KI, KD, *limites, anti_windup=anti_windup)
        temps, vitesses, _ = simuler_regulation(params, correcteur,
                                                CONSIGNE_KMH / MS_VERS_KMH,
                                                DUREE_S, PAS_TEMPS_S)
        vitesses_kmh = vitesses * MS_VERS_KMH
        nom = "avec anti-windup" if anti_windup else "sans anti-windup"
        print(f"{nom} : vitesse max {vitesses_kmh.max():.2f} km/h")
        plt.plot(temps, vitesses_kmh, label=nom)

    plt.axhline(CONSIGNE_KMH, color="gray", linestyle="--", label="Consigne")
    plt.xlabel("Temps (s)")
    plt.ylabel("Vitesse (km/h)")
    plt.title("Force moteur limitée à 4000 N : effet de l'anti-windup")
    plt.legend()
    plt.grid(True)
    plt.show()


if __name__ == "__main__":
    main()
