"""
Critères de réussite du cahier des charges (section 9), vérifiés avec les gains
du réglage manuel (config_regulateur.json).
"""

import pytest

from indicateurs import calculer_indicateurs
from pid import PID
from scenarios import CHANGEMENT_CONSIGNE, MONTEE, simuler_regulation
from vehicule import charger_config


@pytest.fixture
def params():
    return charger_config("config_vehicule.json")


@pytest.fixture
def reglages():
    return charger_config("config_regulateur.json")


def indicateurs(params, reglages, nom_correcteur, scenario):
    gains = reglages["reglage_manuel"][nom_correcteur]
    correcteur = PID(gains["kp"], gains["ki"], gains["kd"],
                     params["force_moteur_min_N"], params["force_moteur_max_N"])
    temps, vitesses, consignes, _ = simuler_regulation(params, correcteur, scenario,
                                                       reglages["pas_temps_s"])
    return calculer_indicateurs(temps, vitesses, consignes, scenario.instant_evenement)


@pytest.mark.parametrize("nom_correcteur", ["PI", "PID"])
def test_erreur_statique_en_pente_inferieure_a_0_1_kmh(params, reglages, nom_correcteur):
    resultat = indicateurs(params, reglages, nom_correcteur, MONTEE)
    assert resultat["erreur_statique_kmh"] < 0.1


@pytest.mark.parametrize("nom_correcteur", ["PI", "PID"])
def test_depassement_changement_de_consigne_inferieur_a_5_pourcent(params, reglages,
                                                                     nom_correcteur):
    resultat = indicateurs(params, reglages, nom_correcteur, CHANGEMENT_CONSIGNE)
    assert resultat["depassement_pourcent"] < 5.0


def test_p_seul_ne_respecte_pas_l_erreur_statique(params, reglages):
    """Le P seul garde une erreur en pente : c'est pour ça qu'il faut un terme intégral."""
    resultat = indicateurs(params, reglages, "P", MONTEE)
    assert resultat["erreur_statique_kmh"] > 0.1
