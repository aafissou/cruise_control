"""
Modèle physique du véhicule.

Équation du mouvement (exigence F1 du cahier des charges) :
    m * dv/dt = F_moteur - F_aero - F_roulement - F_pente

Toutes les grandeurs sont en unités SI (m, s, kg, N, m/s).
"""

import json


def charger_config(chemin_fichier):
    """Lit le fichier JSON des paramètres du véhicule et renvoie un dictionnaire."""
    with open(chemin_fichier, encoding="utf-8") as fichier:
        return json.load(fichier)
