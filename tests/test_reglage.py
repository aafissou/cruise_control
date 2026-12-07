"""Tests du réglage de Ziegler-Nichols. Lancement : python -m pytest"""

import pytest

from indicateurs import calculer_indicateurs
from pid import PID
from reglage import gains_ziegler_nichols, oscillation_s_amortit, regler_par_ziegler_nichols
from scenarios import MONTEE, simuler_regulation
from vehicule import charger_config

DT = 0.01


@pytest.fixture(scope="module")
def params():
    return charger_config("config_vehicule.json")


@pytest.fixture(scope="module")
def resultat_zn(params):
    """La recherche de Ku prend un peu de temps : on ne la fait qu'une fois."""
    return regler_par_ziegler_nichols(params, DT)


def test_table_de_ziegler_nichols():
    """Ku = 1000, Tu = 2 s : PID -> Kp = 600, Ti = 1 s, Td = 0.25 s."""
    gains = gains_ziegler_nichols(1000.0, 2.0)
    assert gains["P"] == pytest.approx({"kp": 500.0, "ki": 0.0, "kd": 0.0})
    assert gains["PI"]["kp"] == pytest.approx(450.0)
    assert gains["PI"]["ki"] == pytest.approx(450.0 / (2.0 / 1.2))
    assert gains["PID"] == pytest.approx({"kp": 600.0, "ki": 600.0, "kd": 150.0})


def test_gain_critique_proche_du_calcul_theorique(resultat_zn):
    """
    Modèle linéarisé à 90 km/h avec 0,5 s de retard : la phase vaut -180° vers
    ω ≈ π / (2 × 0,5) ≈ 3,1 rad/s, d'où Tu ≈ 2 s et Ku ≈ m × ω ≈ 3770 N/(m/s).
    """
    gain_critique, periode_critique, _ = resultat_zn
    assert gain_critique == pytest.approx(3770, rel=0.05)
    assert periode_critique == pytest.approx(2.0, rel=0.05)


def test_stable_sous_le_gain_critique_instable_au_dessus(params, resultat_zn):
    gain_critique, _, _ = resultat_zn
    assert oscillation_s_amortit(params, 0.9 * gain_critique, DT)
    assert not oscillation_s_amortit(params, 1.1 * gain_critique, DT)


def test_pid_ziegler_nichols_annule_l_erreur_en_pente(params, resultat_zn):
    gains = resultat_zn[2]["PID"]
    correcteur = PID(gains["kp"], gains["ki"], gains["kd"],
                     params["force_moteur_min_N"], params["force_moteur_max_N"])
    temps, vitesses, consignes, _ = simuler_regulation(params, correcteur, MONTEE, DT)
    indicateurs = calculer_indicateurs(temps, vitesses, consignes, MONTEE.instant_evenement)
    assert indicateurs["erreur_statique_kmh"] < 0.1
