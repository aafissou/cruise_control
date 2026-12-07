"""
Point d'entrée du projet : lance les 4 scénarios avec les correcteurs P, PI et PID,
affiche le tableau des indicateurs et enregistre le graphique resultat.png.

Lancement : python main.py
"""

import matplotlib

matplotlib.use("Agg")   # pas de fenêtre : on enregistre directement l'image
import matplotlib.pyplot as plt  # noqa: E402

from indicateurs import calculer_indicateurs  # noqa: E402
from pid import PID  # noqa: E402
from scenarios import TOUS_LES_SCENARIOS, simuler_regulation  # noqa: E402
from vehicule import charger_config  # noqa: E402

FICHIER_VEHICULE = "config_vehicule.json"
FICHIER_REGULATEUR = "config_regulateur.json"
FICHIER_RESULTAT = "resultat.png"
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


def tracer(resultats, chemin_image):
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

    figure.suptitle("Régulateur de vitesse : comparaison P, PI, PID")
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


def main():
    params = charger_config(FICHIER_VEHICULE)
    reglages = charger_config(FICHIER_REGULATEUR)

    resultats = simuler_tous(params, reglages["reglage_manuel"], reglages["pas_temps_s"])
    afficher_tableau(resultats)
    tracer(resultats, FICHIER_RESULTAT)
    print(f"\nGraphique enregistré dans {FICHIER_RESULTAT}")


if __name__ == "__main__":
    main()
