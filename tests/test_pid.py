"""Tests du correcteur PID. Lancement : python -m pytest"""

import pytest

from pid import PID

DT = 0.1


def test_terme_proportionnel_seul():
    """P seul : F = Kp * erreur = 100 * (25 - 20) = 500 N."""
    correcteur = PID(kp=100.0, ki=0.0, kd=0.0)
    assert correcteur.calculer(25.0, 20.0, DT) == pytest.approx(500.0)


def test_terme_integral_accumule_l_erreur():
    """I seul : l'intégrale grandit à chaque pas tant que l'erreur reste la même."""
    correcteur = PID(kp=0.0, ki=10.0, kd=0.0)
    premiere_force = correcteur.calculer(25.0, 20.0, DT)   # 10 * (5 * 0.1) = 5 N
    deuxieme_force = correcteur.calculer(25.0, 20.0, DT)   # 10 * (5 * 0.2) = 10 N
    assert premiere_force == pytest.approx(5.0)
    assert deuxieme_force == pytest.approx(10.0)


def test_terme_derive_s_oppose_a_l_acceleration():
    """D seul : si la vitesse augmente, le terme dérivé freine (force négative)."""
    correcteur = PID(kp=0.0, ki=0.0, kd=50.0)
    correcteur.calculer(25.0, 20.0, DT)                  # premier appel : pas de dérivée
    force = correcteur.calculer(25.0, 21.0, DT)          # +1 m/s en 0.1 s
    assert force == pytest.approx(-50.0 * 10.0)


def test_reinitialiser_efface_l_integrale():
    correcteur = PID(kp=0.0, ki=10.0, kd=0.0)
    correcteur.calculer(25.0, 20.0, DT)
    correcteur.reinitialiser()
    assert correcteur.integrale == 0.0


# ---------------------------------------------------------------------------
# Saturation et anti-windup
# ---------------------------------------------------------------------------

def test_saturation_haute():
    """Le PID ne peut pas demander plus que la force maximale du moteur."""
    correcteur = PID(kp=1000.0, ki=0.0, kd=0.0, force_min=0.0, force_max=4000.0)
    assert correcteur.calculer(30.0, 0.0, DT) == pytest.approx(4000.0)


def test_saturation_basse():
    """Le PID ne peut pas demander moins que la force minimale."""
    correcteur = PID(kp=1000.0, ki=0.0, kd=0.0, force_min=0.0, force_max=4000.0)
    assert correcteur.calculer(20.0, 30.0, DT) == pytest.approx(0.0)


def test_anti_windup_gele_l_integrale_en_saturation():
    """Saturé en haut avec une erreur positive : l'intégrale ne doit pas grandir."""
    correcteur = PID(kp=1000.0, ki=10.0, kd=0.0, force_max=4000.0, anti_windup=True)
    for _ in range(10):
        correcteur.calculer(30.0, 0.0, DT)
    assert correcteur.integrale == pytest.approx(0.0)


def test_sans_anti_windup_l_integrale_gonfle():
    """Même situation sans anti-windup : l'intégrale grandit (c'est le windup)."""
    correcteur = PID(kp=1000.0, ki=10.0, kd=0.0, force_max=4000.0, anti_windup=False)
    for _ in range(10):
        correcteur.calculer(30.0, 0.0, DT)
    assert correcteur.integrale == pytest.approx(30.0 * DT * 10)
