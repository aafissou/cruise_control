"""Tests de la simulation en boucle fermée. Lancement : python -m pytest"""

import pytest

from pid import PID
from scenarios import simuler_regulation
from vehicule import charger_config

CONSIGNE_MS = 90 / 3.6


def test_pi_atteint_la_consigne():
    """Un PI doit amener la voiture de 0 à 90 km/h et s'y stabiliser."""
    params = charger_config("config_vehicule.json")
    correcteur = PID(kp=800.0, ki=40.0, kd=0.0)
    _, vitesses, _ = simuler_regulation(params, correcteur, CONSIGNE_MS,
                                        duree=200.0, dt=0.01)
    assert vitesses[-1] == pytest.approx(CONSIGNE_MS, abs=0.1 / 3.6)


def test_p_seul_laisse_une_erreur_statique():
    """Un P seul ne peut pas annuler l'erreur : il faut une erreur pour produire une force."""
    params = charger_config("config_vehicule.json")
    correcteur = PID(kp=800.0, ki=0.0, kd=0.0)
    _, vitesses, _ = simuler_regulation(params, correcteur, CONSIGNE_MS,
                                        duree=200.0, dt=0.01)
    assert vitesses[-1] < CONSIGNE_MS - 0.1
