"""Tests des indicateurs de performance. Lancement : python -m pytest"""

import numpy as np
import pytest

from indicateurs import (
    calculer_indicateurs,
    depassement_pourcent,
    ecart_maximal,
    erreur_statique,
    temps_reponse,
)

# Réponse artificielle : la vitesse passe de 0 à 10 m/s, monte à 11 puis revient à 10.
TEMPS = np.arange(0.0, 10.0, 1.0)                               # 0, 1, ..., 9 s
VITESSES = np.array([0, 5, 9, 11, 10.6, 10.2, 10, 10, 10, 10], dtype=float)
CONSIGNES = np.full(10, 10.0)


def test_erreur_statique_nulle_quand_la_consigne_est_atteinte():
    assert erreur_statique(TEMPS, VITESSES, CONSIGNES) == pytest.approx(0.0)


def test_erreur_statique_mesure_l_ecart_final():
    assert erreur_statique(TEMPS, VITESSES - 0.5, CONSIGNES) == pytest.approx(0.5)


def test_depassement():
    """Pic à 11 pour une consigne de 10 partie de 0 : 1 / 10 = 10 %."""
    assert depassement_pourcent(VITESSES, CONSIGNES, 0) == pytest.approx(10.0)


def test_pas_de_depassement_renvoie_zero():
    vitesses = np.array([0, 5, 8, 9, 9.5, 9.8, 10, 10, 10, 10], dtype=float)
    assert depassement_pourcent(vitesses, CONSIGNES, 0) == 0.0


def test_temps_de_reponse_a_5_pourcent():
    """Bande de ±0.5 m/s autour de 10 : la vitesse y reste à partir de t = 5 s."""
    assert temps_reponse(TEMPS, VITESSES, CONSIGNES, 0) == pytest.approx(5.0)


def test_temps_de_reponse_infini_si_jamais_stabilise():
    vitesses = np.linspace(0.0, 8.0, 10)
    assert temps_reponse(TEMPS, vitesses, CONSIGNES, 0) == float("inf")


def test_ecart_maximal_pendant_une_perturbation():
    """Consigne fixe à 10, chute jusqu'à 9.2 : écart max 0.8."""
    vitesses = np.array([10, 10, 9.6, 9.2, 9.5, 9.9, 10, 10, 10, 10], dtype=float)
    assert ecart_maximal(vitesses, CONSIGNES, 0) == pytest.approx(0.8)


def test_indicateurs_non_definis_selon_le_type_d_essai():
    """Changement de consigne : pas d'écart max. Perturbation : pas de dépassement."""
    changement = calculer_indicateurs(TEMPS, VITESSES, CONSIGNES, 0.0)
    assert changement["ecart_max_kmh"] is None

    vitesses_perturbees = np.array([10, 10, 9.6, 9.2, 9.5, 9.9, 10, 10, 10, 10], dtype=float)
    perturbation = calculer_indicateurs(TEMPS, vitesses_perturbees, CONSIGNES, 0.0)
    assert perturbation["depassement_pourcent"] is None
    assert perturbation["temps_reponse_s"] is None
