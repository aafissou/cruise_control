"""Tests du modèle de véhicule. Lancement : python -m pytest"""

import pytest

from vehicule import charger_config, force_aero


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
