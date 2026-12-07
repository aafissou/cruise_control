"""
Réglage des gains par la méthode de Ziegler-Nichols en boucle fermée (exigence F7).

Principe (« méthode du pompage ») :
    1. on régule avec un correcteur P seul ;
    2. on augmente Kp jusqu'à ce que la vitesse oscille sans s'amortir ni grossir :
       c'est le gain critique Ku, et la période de l'oscillation est Tu ;
    3. on en déduit les gains avec les formules de Ziegler-Nichols.

L'essai se fait sans saturation (petits mouvements autour de 90 km/h) : on veut
le comportement « linéaire » du véhicule, pas les limites du moteur.
Sans le retard moteur, le véhicule (premier ordre) n'oscillerait jamais en P seul.
"""

import numpy as np

from pid import PID
from scenarios import KMH_VERS_MS, Scenario, constante, simuler_regulation

VITESSE_ESSAI = 90 * KMH_VERS_MS
DUREE_ESSAI_S = 60.0
KP_MIN, KP_MAX = 1.0, 1e5
ITERATIONS_DICHOTOMIE = 40

# Formules de Ziegler-Nichols : Kp = a * Ku, Ti = b * Tu, Td = c * Tu
TABLE_ZIEGLER_NICHOLS = {
    "P":   (0.50, None, None),
    "PI":  (0.45, 1 / 1.2, None),
    "PID": (0.60, 1 / 2, 1 / 8),
}


def essai_p_seul(params, kp, dt):
    """Simule le P seul autour de 90 km/h, sans saturation. Renvoie temps et vitesses."""
    scenario = Scenario("Essai de pompage", DUREE_ESSAI_S, VITESSE_ESSAI,
                        constante(VITESSE_ESSAI))
    temps, vitesses, _, _ = simuler_regulation(params, PID(kp, 0.0, 0.0), scenario, dt)
    return temps, vitesses


def amplitudes_oscillation(temps, vitesses):
    """
    Amplitude crête à crête de l'oscillation sur l'avant-dernier et le dernier quart
    de l'essai. Si la seconde est plus grande, l'oscillation grossit (instable).
    """
    quart = temps[-1] / 4
    troisieme_quart = (temps >= 2 * quart) & (temps < 3 * quart)
    dernier_quart = temps >= 3 * quart
    amplitude_avant = np.ptp(vitesses[troisieme_quart])
    amplitude_apres = np.ptp(vitesses[dernier_quart])
    return amplitude_avant, amplitude_apres


def oscillation_s_amortit(params, kp, dt):
    """
    Vrai si, avec ce gain, l'oscillation diminue au cours du temps (système stable).

    Si la vitesse tombe à 0, l'oscillation a tellement grossi que la butée
    « pas de marche arrière » la limite : c'est instable, même si l'amplitude
    semble ensuite constante.
    """
    temps, vitesses = essai_p_seul(params, kp, dt)
    if vitesses.min() <= 0.0:
        return False
    amplitude_avant, amplitude_apres = amplitudes_oscillation(temps, vitesses)
    return amplitude_apres < amplitude_avant


def trouver_gain_critique(params, dt):
    """Cherche Ku par dichotomie : le plus petit Kp pour lequel l'oscillation ne s'amortit plus."""
    kp_stable, kp_instable = KP_MIN, KP_MAX
    for _ in range(ITERATIONS_DICHOTOMIE):
        kp_milieu = (kp_stable + kp_instable) / 2
        if oscillation_s_amortit(params, kp_milieu, dt):
            kp_stable = kp_milieu
        else:
            kp_instable = kp_milieu
    return (kp_stable + kp_instable) / 2


def mesurer_periode(temps, vitesses):
    """Période moyenne (s) entre deux maximums successifs, sur la seconde moitié de l'essai."""
    seconde_moitie = temps >= temps[-1] / 2
    t, v = temps[seconde_moitie], vitesses[seconde_moitie]
    est_un_maximum = (v[1:-1] > v[:-2]) & (v[1:-1] >= v[2:])
    instants_maximums = t[1:-1][est_un_maximum]
    return float(np.mean(np.diff(instants_maximums)))


def gains_ziegler_nichols(gain_critique, periode_critique):
    """Applique la table de Ziegler-Nichols. Renvoie {nom: {"kp", "ki", "kd"}}."""
    gains = {}
    for nom, (coef_kp, coef_ti, coef_td) in TABLE_ZIEGLER_NICHOLS.items():
        kp = coef_kp * gain_critique
        ki = kp / (coef_ti * periode_critique) if coef_ti else 0.0
        kd = kp * coef_td * periode_critique if coef_td else 0.0
        gains[nom] = {"kp": kp, "ki": ki, "kd": kd}
    return gains


def regler_par_ziegler_nichols(params, dt):
    """Méthode complète. Renvoie (Ku, Tu, gains pour P, PI et PID)."""
    gain_critique = trouver_gain_critique(params, dt)
    temps, vitesses = essai_p_seul(params, gain_critique, dt)
    periode_critique = mesurer_periode(temps, vitesses)
    return gain_critique, periode_critique, gains_ziegler_nichols(gain_critique, periode_critique)
