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


def test_force_reste_dans_les_limites_du_moteur():
    params = charger_config("config_vehicule.json")
    correcteur = PID(800.0, 40.0, 0.0,
                     params["force_moteur_min_N"], params["force_moteur_max_N"])
    _, _, forces = simuler_regulation(params, correcteur, CONSIGNE_MS,
                                      duree=100.0, dt=0.01)
    assert forces.max() <= params["force_moteur_max_N"]
    assert forces.min() >= params["force_moteur_min_N"]


def test_anti_windup_reduit_le_depassement():
    """Démarrage de 0 à 90 km/h : l'anti-windup doit limiter le dépassement."""
    params = charger_config("config_vehicule.json")
    limites = (params["force_moteur_min_N"], params["force_moteur_max_N"])

    avec = PID(800.0, 40.0, 0.0, *limites, anti_windup=True)
    sans = PID(800.0, 40.0, 0.0, *limites, anti_windup=False)
    _, vitesses_avec, _ = simuler_regulation(params, avec, CONSIGNE_MS, 100.0, 0.01)
    _, vitesses_sans, _ = simuler_regulation(params, sans, CONSIGNE_MS, 100.0, 0.01)

    assert vitesses_avec.max() < vitesses_sans.max()
