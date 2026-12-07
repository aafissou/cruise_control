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
