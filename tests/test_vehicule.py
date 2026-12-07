"""Tests du modèle de véhicule. Lancement : python -m pytest"""

from vehicule import charger_config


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
