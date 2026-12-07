"""
Correcteur PID du régulateur de vitesse.

Entrée : la consigne et la mesure de vitesse (m/s).
Sortie : la force moteur demandée (N), limitée entre force_min et force_max.

    F = Kp * e + Ki * intégrale(e) + Kd * dérivée
    avec e = consigne - mesure
"""

import math


class PID:
    """Correcteur PID à temps discret, avec saturation et anti-windup."""

    def __init__(self, kp, ki, kd,
                 force_min=-math.inf, force_max=math.inf, anti_windup=True):
        self.kp = kp   # gain proportionnel (N par m/s d'erreur)
        self.ki = ki   # gain intégral (N par m d'erreur accumulée)
        self.kd = kd   # gain dérivé (N par m/s² de variation)
        self.force_min = force_min   # le moteur ne peut pas descendre sous cette force
        self.force_max = force_max   # ni dépasser celle-ci
        self.anti_windup = anti_windup
        self.reinitialiser()

    def reinitialiser(self):
        """Remet à zéro la mémoire du correcteur (intégrale et mesure précédente)."""
        self.integrale = 0.0
        self.mesure_precedente = None

    def demarrer_en_regime_etabli(self, force, mesure):
        """
        Prépare le PID comme s'il tenait déjà la vitesse depuis longtemps.

        En régime établi l'erreur est nulle, donc toute la force vient du terme
        intégral : on choisit l'intégrale pour que Ki * intégrale = force.
        Un correcteur sans terme intégral (P seul) ne peut pas être préparé ainsi.
        """
        if self.ki != 0:
            self.integrale = force / self.ki
        self.mesure_precedente = mesure

    def calculer(self, consigne, mesure, dt):
        """Calcule la force moteur (saturée) à appliquer pour ce pas de temps."""
        erreur = consigne - mesure

        terme_p = self.kp * erreur
        terme_d = self._terme_derive(mesure, dt)

        integrale_candidate = self.integrale + erreur * dt
        force_brute = terme_p + self.ki * integrale_candidate + terme_d
        force = self._saturer(force_brute)

        if not (self.anti_windup and self._integration_aggrave_saturation(force_brute, force, erreur)):
            self.integrale = integrale_candidate

        return force

    def _saturer(self, force):
        """Limite la force entre force_min et force_max (limites physiques du moteur)."""
        return min(max(force, self.force_min), self.force_max)

    @staticmethod
    def _integration_aggrave_saturation(force_brute, force, erreur):
        """
        Anti-windup par intégration conditionnelle.

        Si la sortie est saturée et que l'erreur pousse encore dans le même sens,
        intégrer ne sert à rien : l'intégrale gonflerait (« windup ») et provoquerait
        un gros dépassement plus tard. On gèle donc l'intégrale dans ce cas.
        """
        depassement = force_brute - force   # > 0 si saturé en haut, < 0 si en bas
        return depassement * erreur > 0

    def _terme_derive(self, mesure, dt):
        """
        Terme dérivé calculé sur la mesure et non sur l'erreur.

        Si la consigne change brutalement, la dérivée de l'erreur serait énorme
        (« coup de dérivée »). Dériver la mesure évite ce pic :
        quand la consigne est constante, -d(mesure)/dt = d(erreur)/dt.
        """
        if self.mesure_precedente is None:
            derivee = 0.0
        else:
            derivee = -(mesure - self.mesure_precedente) / dt

        self.mesure_precedente = mesure
        return self.kd * derivee


def creer_pid(gains, params):
    """
    Crée un PID à partir d'un jeu de gains {"kp", "ki", "kd"} (config_regulateur.json)
    et des limites de force du moteur (config_vehicule.json).
    """
    return PID(gains["kp"], gains["ki"], gains["kd"],
               params["force_moteur_min_N"], params["force_moteur_max_N"])
