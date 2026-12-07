"""
Indicateurs de performance du régulateur (exigence F6).

- Erreur statique : écart entre consigne et vitesse une fois stabilisé.
- Dépassement (%) : de combien la vitesse dépasse la nouvelle consigne,
  en pourcentage de l'amplitude du changement de consigne.
- Temps de réponse à 5 % : temps au bout duquel la vitesse reste dans une bande
  de ±5 % de l'amplitude du changement autour de la consigne finale.
- Écart maximal : plus grande chute de vitesse lors d'une perturbation (pente, vent).

Le dépassement et le temps de réponse n'ont de sens que si la consigne change ;
l'écart maximal n'a de sens que si la consigne reste fixe. Sinon on renvoie None.
"""

import numpy as np

MS_VERS_KMH = 3.6
FENETRE_REGIME_ETABLI_S = 2.0
AMPLITUDE_MINIMALE = 1e-6


def erreur_statique(temps, vitesses, consignes):
    """Erreur moyenne (m/s) sur les dernières secondes de la simulation."""
    fin = temps >= temps[-1] - FENETRE_REGIME_ETABLI_S
    return float(np.mean(np.abs(consignes[fin] - vitesses[fin])))


def amplitude_changement(vitesses, consignes):
    """
    Écart (m/s) entre la vitesse de départ et la consigne finale.
    Il est nul pour un essai de perturbation (la consigne ne bouge pas).
    """
    return consignes[-1] - vitesses[0]


def depassement_pourcent(vitesses, consignes, indice_debut):
    """Dépassement de la consigne finale, en % de l'amplitude du changement."""
    amplitude = amplitude_changement(vitesses, consignes)
    if abs(amplitude) < AMPLITUDE_MINIMALE:
        return None

    vitesses_apres = vitesses[indice_debut:]
    pic = vitesses_apres.max() if amplitude > 0 else vitesses_apres.min()
    depassement = (pic - consignes[-1]) / amplitude * 100
    return max(float(depassement), 0.0)


def temps_reponse(temps, vitesses, consignes, indice_debut, tolerance=0.05):
    """
    Temps (s) après le changement au bout duquel la vitesse reste dans
    ±tolerance × amplitude autour de la consigne finale.
    Renvoie inf si la vitesse n'est pas encore dans la bande à la fin.
    """
    amplitude = amplitude_changement(vitesses, consignes)
    if abs(amplitude) < AMPLITUDE_MINIMALE:
        return None

    bande = tolerance * abs(amplitude)
    hors_bande = np.abs(vitesses[indice_debut:] - consignes[-1]) > bande
    if not hors_bande.any():
        return 0.0
    dernier_hors_bande = indice_debut + int(np.nonzero(hors_bande)[0][-1])
    if dernier_hors_bande == len(temps) - 1:
        return float("inf")
    return float(temps[dernier_hors_bande + 1] - temps[indice_debut])


def ecart_maximal(vitesses, consignes, indice_debut):
    """Plus grand écart (m/s) entre consigne et vitesse pendant une perturbation."""
    if abs(amplitude_changement(vitesses, consignes)) >= AMPLITUDE_MINIMALE:
        return None
    return float(np.max(np.abs(consignes[indice_debut:] - vitesses[indice_debut:])))


def calculer_indicateurs(temps, vitesses, consignes, instant_evenement):
    """
    Calcule tous les indicateurs d'une simulation.

    Renvoie un dictionnaire ; les vitesses sont converties en km/h.
    """
    indice_debut = int(np.searchsorted(temps, instant_evenement))
    ecart = ecart_maximal(vitesses, consignes, indice_debut)

    return {
        "erreur_statique_kmh": erreur_statique(temps, vitesses, consignes) * MS_VERS_KMH,
        "depassement_pourcent": depassement_pourcent(vitesses, consignes, indice_debut),
        "temps_reponse_s": temps_reponse(temps, vitesses, consignes, indice_debut),
        "ecart_max_kmh": None if ecart is None else ecart * MS_VERS_KMH,
    }
