"""
Point d'entrée du projet.

Étape 1 : simulation du véhicule seul avec une force moteur constante
(boucle ouverte), puis tracé de la vitesse en km/h.

Lancement : python main.py
"""

import matplotlib.pyplot as plt

from vehicule import charger_config, simuler

FICHIER_CONFIG = "config_vehicule.json"
FORCE_MOTEUR_N = 500.0   # force moteur constante (N)
DUREE_S = 300.0          # durée simulée (s)
PAS_TEMPS_S = 0.01       # pas d'intégration (s)
MS_VERS_KMH = 3.6        # 1 m/s = 3.6 km/h


def main():
    params = charger_config(FICHIER_CONFIG)

    temps, vitesses = simuler(params, FORCE_MOTEUR_N, DUREE_S, PAS_TEMPS_S)
    vitesses_kmh = vitesses * MS_VERS_KMH

    print(f"Vitesse finale : {vitesses_kmh[-1]:.1f} km/h")

    plt.plot(temps, vitesses_kmh)
    plt.xlabel("Temps (s)")
    plt.ylabel("Vitesse (km/h)")
    plt.title(f"Boucle ouverte : force moteur constante de {FORCE_MOTEUR_N:.0f} N")
    plt.grid(True)
    plt.show()


if __name__ == "__main__":
    main()
