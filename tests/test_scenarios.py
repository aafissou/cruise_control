"""Tests des scénarios et de la simulation en boucle fermée. Lancement : python -m pytest"""

import pytest

from pid import PID
from scenarios import (
    CHANGEMENT_CONSIGNE,
    DEMARRAGE,
    MONTEE,
    VENT_DE_FACE,
    Scenario,
    SimulationRegulation,
    constante,
    echelon,
    force_equilibre,
    simuler_regulation,
)
from vehicule import charger_config

DT = 0.01
KMH = 1 / 3.6


@pytest.fixture
def params():
    return charger_config("config_vehicule.json")


def pid_limite(params, kp, ki, kd, anti_windup=True):
    """PID avec les limites de force du moteur lues dans la configuration."""
    return PID(kp, ki, kd, params["force_moteur_min_N"], params["force_moteur_max_N"],
               anti_windup=anti_windup)


# ---------------------------------------------------------------------------
# Fonctions du temps
# ---------------------------------------------------------------------------

def test_echelon_change_de_valeur_a_l_instant_donne():
    fonction = echelon(10.0, 1.0, 2.0)
    assert fonction(9.99) == 1.0
    assert fonction(10.0) == 2.0


def test_constante():
    assert constante(3.0)(123.0) == 3.0


# ---------------------------------------------------------------------------
# Boucle fermée
# ---------------------------------------------------------------------------

def test_pi_atteint_la_consigne(params):
    """Un PI doit amener la voiture de 0 à 90 km/h et s'y stabiliser."""
    _, vitesses, consignes, _ = simuler_regulation(params, pid_limite(params, 800, 40, 0),
                                                   DEMARRAGE, DT)
    assert vitesses[-1] == pytest.approx(consignes[-1], abs=0.1 * KMH)


def test_p_seul_laisse_une_erreur_statique(params):
    """Un P seul ne peut pas annuler l'erreur : il faut une erreur pour produire une force."""
    _, vitesses, consignes, _ = simuler_regulation(params, pid_limite(params, 800, 0, 0),
                                                   DEMARRAGE, DT)
    assert vitesses[-1] < consignes[-1] - 0.1


def test_force_reste_dans_les_limites_du_moteur(params):
    _, _, _, forces = simuler_regulation(params, pid_limite(params, 800, 40, 0),
                                         DEMARRAGE, DT)
    assert forces.max() <= params["force_moteur_max_N"]
    assert forces.min() >= params["force_moteur_min_N"]


def test_anti_windup_reduit_le_depassement(params):
    """Démarrage de 0 à 90 km/h : l'anti-windup doit limiter le dépassement."""
    _, avec, _, _ = simuler_regulation(params, pid_limite(params, 800, 40, 0, True),
                                       DEMARRAGE, DT)
    _, sans, _, _ = simuler_regulation(params, pid_limite(params, 800, 40, 0, False),
                                       DEMARRAGE, DT)
    assert avec.max() < sans.max()


def test_depart_en_regime_etabli_ne_bouge_pas(params):
    """Lancé à 90 km/h sans perturbation, le PI doit garder exactement la vitesse."""
    scenario = Scenario("Croisière", 20.0, 90 * KMH, constante(90 * KMH))
    _, vitesses, _, _ = simuler_regulation(params, pid_limite(params, 800, 40, 0),
                                           scenario, DT)
    assert max(abs(vitesses - 90 * KMH)) < 1e-6


def test_force_equilibre_sur_le_plat(params):
    """À 90 km/h sur le plat : aéro 252.7 N + roulement 141.3 N ≈ 394 N."""
    assert force_equilibre(25.0, 0.0, 0.0, params) == pytest.approx(393.9, abs=0.1)


# ---------------------------------------------------------------------------
# Les perturbations ralentissent bien la voiture
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("scenario", [MONTEE, VENT_DE_FACE])
def test_perturbation_fait_baisser_la_vitesse(params, scenario):
    _, vitesses, consignes, _ = simuler_regulation(params, pid_limite(params, 800, 40, 0),
                                                   scenario, DT)
    assert vitesses.min() < consignes[0] - 0.5 * KMH


def test_changement_de_consigne_suivi(params):
    _, vitesses, consignes, _ = simuler_regulation(params, pid_limite(params, 800, 40, 0),
                                                   CHANGEMENT_CONSIGNE, DT)
    assert vitesses[-1] == pytest.approx(110 * KMH, abs=0.1 * KMH)


# ---------------------------------------------------------------------------
# Simulation pas à pas (utilisée par la visualisation)
# ---------------------------------------------------------------------------

def test_simulation_pas_a_pas_avance_le_temps_et_la_position(params):
    """À 90 km/h (25 m/s), en 1 s la voiture parcourt environ 25 m."""
    simulation = SimulationRegulation(params, pid_limite(params, 800, 40, 0), MONTEE, DT)
    for _ in range(100):
        simulation.avancer()
    assert simulation.temps == pytest.approx(1.0)
    assert simulation.position == pytest.approx(25.0, rel=0.01)


def test_simulation_pas_a_pas_se_termine(params):
    simulation = SimulationRegulation(params, pid_limite(params, 800, 40, 0), DEMARRAGE, DT)
    while not simulation.est_terminee():
        simulation.avancer()
    assert simulation.temps == pytest.approx(DEMARRAGE.duree)
