"""
Point d'entrée du projet.

Étape 2 : régulation de vitesse par PID, de 0 à 90 km/h sur le plat.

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
    correcteur = PID(KP, KI, KD)

    temps, vitesses, _ = simuler_regulation(params, correcteur,
                                            CONSIGNE_KMH / MS_VERS_KMH,
                                            DUREE_S, PAS_TEMPS_S)
    vitesses_kmh = vitesses * MS_VERS_KMH
    print(f"Vitesse finale : {vitesses_kmh[-1]:.2f} km/h (consigne {CONSIGNE_KMH} km/h)")

    plt.plot(temps, vitesses_kmh, label="Vitesse")
    plt.axhline(CONSIGNE_KMH, color="gray", linestyle="--", label="Consigne")
    plt.xlabel("Temps (s)")
    plt.ylabel("Vitesse (km/h)")
    plt.title("Régulation PID de 0 à 90 km/h")
    plt.legend()
    plt.grid(True)
    plt.show()


if __name__ == "__main__":
    main()
