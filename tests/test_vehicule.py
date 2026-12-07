"""Tests du modèle de véhicule. Lancement : python -m pytest"""

import math

import pytest

from vehicule import (
    acceleration,
    charger_config,
    force_aero,
    force_pente,
    force_roulement,
    pas_euler,
    simuler,
)


def test_charger_config_lit_les_parametres():
    """Le fichier de configuration doit contenir tous les paramètres attendus."""
    params = charger_config("config_vehicule.json")

    cles_attendues = [
        "masse_kg",
        "coefficient_trainee_Cd",
        "surface_frontale_m2",
        "coefficient_roulement_Crr",
        "masse_volumique_air_kg_m3",
        "gravite_m_s2",
    ]
    for cle in cles_attendues:
        assert cle in params

    assert params["masse_kg"] > 0


# ---------------------------------------------------------------------------
# Force aérodynamique
# ---------------------------------------------------------------------------

def test_force_aero_nulle_a_l_arret_sans_vent():
    """Voiture arrêtée et pas de vent : aucune traînée."""
    params = charger_config("config_vehicule.json")
    assert force_aero(0.0, 0.0, params) == pytest.approx(0.0)


def test_force_aero_valeur_calculee_a_la_main():
    """À 30 m/s sans vent : 0.5 * 1.225 * 0.30 * 2.2 * 30² = 363.825 N."""
    params = charger_config("config_vehicule.json")
    assert force_aero(30.0, 0.0, params) == pytest.approx(363.825)


def test_vent_de_face_equivaut_a_rouler_plus_vite():
    """20 m/s avec 10 m/s de vent de face = même traînée qu'à 30 m/s sans vent."""
    params = charger_config("config_vehicule.json")
    assert force_aero(20.0, 10.0, params) == pytest.approx(force_aero(30.0, 0.0, params))


# ---------------------------------------------------------------------------
# Force de pente
# ---------------------------------------------------------------------------

def test_force_pente_nulle_sur_le_plat():
    params = charger_config("config_vehicule.json")
    assert force_pente(0.0, params) == pytest.approx(0.0)


def test_force_pente_montee_5_pourcent():
    """Montée de 5 % : 1200 * 9.81 * sin(arctan(0.05)) ≈ 587.9 N."""
    params = charger_config("config_vehicule.json")
    assert force_pente(0.05, params) == pytest.approx(587.9, abs=0.1)


def test_force_pente_negative_en_descente():
    """En descente, la pente pousse la voiture : la force est négative."""
    params = charger_config("config_vehicule.json")
    assert force_pente(-0.05, params) == pytest.approx(-force_pente(0.05, params))


# ---------------------------------------------------------------------------
# Force de roulement
# ---------------------------------------------------------------------------

def test_force_roulement_sur_le_plat():
    """Sur le plat : 0.012 * 1200 * 9.81 = 141.264 N."""
    params = charger_config("config_vehicule.json")
    assert force_roulement(20.0, 0.0, params) == pytest.approx(141.264)


def test_force_roulement_nulle_a_l_arret():
    """À l'arrêt, le roulement ne doit pas faire reculer la voiture."""
    params = charger_config("config_vehicule.json")
    assert force_roulement(0.0, 0.0, params) == pytest.approx(0.0)


def test_force_roulement_plus_faible_en_pente():
    """En pente, la voiture appuie moins sur la route (cos < 1)."""
    params = charger_config("config_vehicule.json")
    assert force_roulement(20.0, 0.05, params) < force_roulement(20.0, 0.0, params)


# ---------------------------------------------------------------------------
# Accélération
# ---------------------------------------------------------------------------

def test_acceleration_nulle_a_l_arret_sans_moteur():
    """Voiture arrêtée sur le plat, moteur coupé : elle reste immobile."""
    params = charger_config("config_vehicule.json")
    assert acceleration(0.0, 0.0, 0.0, 0.0, params) == pytest.approx(0.0)


def test_acceleration_au_demarrage():
    """À l'arrêt, sur le plat : a = F / m = 1200 N / 1200 kg = 1 m/s²."""
    params = charger_config("config_vehicule.json")
    assert acceleration(0.0, 1200.0, 0.0, 0.0, params) == pytest.approx(1.0)


def test_acceleration_negative_moteur_coupe():
    """Moteur coupé en roulant : les forces résistantes ralentissent la voiture."""
    params = charger_config("config_vehicule.json")
    assert acceleration(30.0, 0.0, 0.0, 0.0, params) < 0.0


# ---------------------------------------------------------------------------
# Pas d'Euler
# ---------------------------------------------------------------------------

def test_pas_euler_calcul():
    """10 m/s + 0.5 s * 2 m/s² = 11 m/s."""
    assert pas_euler(10.0, 2.0, 0.5) == pytest.approx(11.0)


def test_pas_euler_pas_de_vitesse_negative():
    """Un fort freinage ne doit pas faire passer la vitesse sous 0."""
    assert pas_euler(0.1, -5.0, 0.1) == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# Simulation en boucle ouverte
# ---------------------------------------------------------------------------

def test_simulation_voiture_arretee_reste_arretee():
    """Sans moteur, sur le plat, une voiture à l'arrêt reste à 0."""
    params = charger_config("config_vehicule.json")
    _, vitesses = simuler(params, force_moteur=0.0, duree=10.0, dt=0.01)
    assert max(vitesses) == pytest.approx(0.0)


def test_simulation_atteint_la_vitesse_d_equilibre():
    """
    Avec une force constante, la vitesse se stabilise quand
    F_moteur = F_roulement + F_aero, soit v = racine((F - Crr*m*g) / (0.5*rho*Cd*A)).
    """
    params = charger_config("config_vehicule.json")
    force_moteur = 500.0
    _, vitesses = simuler(params, force_moteur, duree=600.0, dt=0.01)

    force_roulement_plat = 0.012 * 1200 * 9.81
    coefficient_aero = 0.5 * 1.225 * 0.30 * 2.2
    vitesse_equilibre = math.sqrt((force_moteur - force_roulement_plat) / coefficient_aero)

    assert vitesses[-1] == pytest.approx(vitesse_equilibre, rel=0.01)


def test_simulation_montee_reduit_la_vitesse_finale():
    """Avec la même force moteur, on va moins vite en montée que sur le plat."""
    params = charger_config("config_vehicule.json")
    _, vitesses_plat = simuler(params, 500.0, duree=600.0, dt=0.01)
    _, vitesses_montee = simuler(params, 500.0, duree=600.0, dt=0.01, pente=0.02)
    assert vitesses_montee[-1] < vitesses_plat[-1]
