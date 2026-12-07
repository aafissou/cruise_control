"""
Point d'entrée du projet.

1. Réglage manuel : les 4 scénarios avec P, PI et PID -> tableau + resultat.png
2. Réglage de Ziegler-Nichols : calcul des gains, puis comparaison du PID manuel
   et du PID de Ziegler-Nichols -> tableau + comparaison_reglages.png

Lancement : python main.py
"""

import matplotlib

matplotlib.use("Agg")   # pas de fenêtre : on enregistre directement l'image
import matplotlib.pyplot as plt  # noqa: E402

from indicateurs import calculer_indicateurs  # noqa: E402
from pid import PID  # noqa: E402
from reglage import regler_par_ziegler_nichols  # noqa: E402
from scenarios import TOUS_LES_SCENARIOS, simuler_regulation  # noqa: E402
from vehicule import charger_config  # noqa: E402

FICHIER_VEHICULE = "config_vehicule.json"
FICHIER_REGULATEUR = "config_regulateur.json"
FICHIER_RESULTAT = "resultat.png"
FICHIER_COMPARAISON = "comparaison_reglages.png"
MS_VERS_KMH = 3.6


def creer_pid(gains, params):
    """Crée un PID avec les gains donnés et les limites du moteur."""
    return PID(gains["kp"], gains["ki"], gains["kd"],
               params["force_moteur_min_N"], params["force_moteur_max_N"])


def simuler_tous(params, jeux_de_gains, dt):
    """
    Simule chaque scénario avec chaque correcteur.

    Renvoie une liste de résultats : (scénario, nom du correcteur, temps, vitesses,
    consignes, indicateurs).
    """
    resultats = []
    for scenario in TOUS_LES_SCENARIOS:
        for nom_correcteur, gains in jeux_de_gains.items():
            temps, vitesses, consignes, _ = simuler_regulation(
                params, creer_pid(gains, params), scenario, dt)
            indicateurs = calculer_indicateurs(temps, vitesses, consignes,
                                               scenario.instant_evenement)
            resultats.append((scenario, nom_correcteur, temps, vitesses,
                              consignes, indicateurs))
    return resultats


def tracer(resultats, chemin_image, titre):
    """Un graphique par scénario, avec les correcteurs superposés (exigence F5)."""
    figure, axes = plt.subplots(2, 2, figsize=(13, 8))
    axe_par_scenario = dict(zip([s.nom for s in TOUS_LES_SCENARIOS], axes.flat))

    consigne_par_scenario = {}
    for scenario, nom_correcteur, temps, vitesses, consignes, _ in resultats:
        axe = axe_par_scenario[scenario.nom]
        axe.plot(temps, vitesses * MS_VERS_KMH, label=nom_correcteur)
        consigne_par_scenario[scenario.nom] = (temps, consignes)

    for scenario in TOUS_LES_SCENARIOS:
        axe = axe_par_scenario[scenario.nom]
        temps, consignes = consigne_par_scenario[scenario.nom]
        axe.plot(temps, consignes * MS_VERS_KMH, "k--", label="Consigne")
        axe.set_title(scenario.nom)
        axe.set_xlabel("Temps (s)")
        axe.set_ylabel("Vitesse (km/h)")
        axe.grid(True)
        axe.legend()

    figure.suptitle(titre)
    figure.tight_layout()
    figure.savefig(chemin_image, dpi=120)
    plt.close(figure)


def formater(valeur, decimales=2):
    """Affiche un nombre, « — » s'il n'a pas de sens, « ∞ » s'il est infini."""
    if valeur is None:
        return "—"
    if valeur == float("inf"):
        return "∞"
    return f"{valeur:.{decimales}f}"


def afficher_tableau(resultats):
    """Affiche les indicateurs sous forme de tableau Markdown (copiable dans le README)."""
    print("| Scénario | Correcteur | Erreur statique (km/h) | Dépassement (%) "
          "| Temps de réponse 5 % (s) | Écart max (km/h) |")
    print("|---|---|---|---|---|---|")
    for scenario, nom_correcteur, _, _, _, ind in resultats:
        print(f"| {scenario.nom} | {nom_correcteur} "
              f"| {formater(ind['erreur_statique_kmh'], 3)} "
              f"| {formater(ind['depassement_pourcent'])} "
              f"| {formater(ind['temps_reponse_s'])} "
              f"| {formater(ind['ecart_max_kmh'])} |")


def afficher_gains(jeux_de_gains):
    """Affiche Kp, Ki et Kd de chaque correcteur."""
    for nom, gains in jeux_de_gains.items():
        print(f"  {nom:4s} Kp = {gains['kp']:8.1f}   Ki = {gains['ki']:8.1f}   "
              f"Kd = {gains['kd']:7.1f}")


def main():
    params = charger_config(FICHIER_VEHICULE)
    reglages = charger_config(FICHIER_REGULATEUR)
    dt = reglages["pas_temps_s"]

    print("=== Réglage manuel ===")
    afficher_gains(reglages["reglage_manuel"])
    print()
    resultats = simuler_tous(params, reglages["reglage_manuel"], dt)
    afficher_tableau(resultats)
    tracer(resultats, FICHIER_RESULTAT, "Régulateur de vitesse : comparaison P, PI, PID")
    print(f"\nGraphique enregistré dans {FICHIER_RESULTAT}")

    print("\n=== Réglage de Ziegler-Nichols ===")
    gain_critique, periode_critique, gains_zn = regler_par_ziegler_nichols(params, dt)
    print(f"  Gain critique Ku = {gain_critique:.1f} N/(m/s), "
          f"période critique Tu = {periode_critique:.2f} s")
    afficher_gains(gains_zn)
    print()
    comparaison = {
        "PID manuel": reglages["reglage_manuel"]["PID"],
        "PID Ziegler-Nichols": gains_zn["PID"],
    }
    resultats = simuler_tous(params, comparaison, dt)
    afficher_tableau(resultats)
    tracer(resultats, FICHIER_COMPARAISON, "PID : réglage manuel ou Ziegler-Nichols")
    print(f"\nGraphique enregistré dans {FICHIER_COMPARAISON}")


if __name__ == "__main__":
    main()
