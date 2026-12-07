"""
Correcteur PID du régulateur de vitesse.

Entrée : la consigne et la mesure de vitesse (m/s).
Sortie : la force moteur demandée (N).

    F = Kp * e + Ki * intégrale(e) + Kd * dérivée
    avec e = consigne - mesure
"""


class PID:
    """Correcteur PID à temps discret."""

    def __init__(self, kp, ki, kd):
        self.kp = kp   # gain proportionnel (N par m/s d'erreur)
        self.ki = ki   # gain intégral (N par m d'erreur accumulée)
        self.kd = kd   # gain dérivé (N par m/s² de variation)
        self.reinitialiser()

    def reinitialiser(self):
        """Remet à zéro la mémoire du correcteur (intégrale et mesure précédente)."""
        self.integrale = 0.0
        self.mesure_precedente = None

    def calculer(self, consigne, mesure, dt):
        """Calcule la force moteur à appliquer pour ce pas de temps."""
        erreur = consigne - mesure

        terme_p = self.kp * erreur

        self.integrale += erreur * dt
        terme_i = self.ki * self.integrale

        terme_d = self._terme_derive(mesure, dt)

        return terme_p + terme_i + terme_d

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
