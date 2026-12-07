"""
Visualisation animée de la simulation en temps réel.

    - en haut : le véhicule sur la route (roues, marquages, pente, vent) ;
    - à droite : le tableau de bord (vitesse, consigne, forces...) ;
    - en bas : les courbes de vitesse et de force tracées au fil du temps.

Lancement :
    python visualisation.py                     # montée de 5 %, PID, temps réel
    python visualisation.py vent --correcteur P # autre scénario, autre correcteur
    python visualisation.py consigne --lecture 2   # lecture 2 fois plus rapide
    python visualisation.py montee --gif simulation.gif   # enregistre un GIF

Touche espace : pause / reprise.
"""

import argparse
import math
import sys
import time

import matplotlib

if "--gif" in sys.argv:
    matplotlib.use("Agg")   # pas de fenêtre pour l'enregistrement
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle  # noqa: E402
from matplotlib.transforms import Affine2D  # noqa: E402

from pid import creer_pid  # noqa: E402
from scenarios import (  # noqa: E402
    CHANGEMENT_CONSIGNE,
    DEMARRAGE,
    MONTEE,
    VENT_DE_FACE,
    SimulationRegulation,
    simuler_regulation,
)
from vehicule import charger_config, force_aero, force_pente, force_roulement  # noqa: E402

SCENARIOS = {
    "demarrage": DEMARRAGE,
    "montee": MONTEE,
    "consigne": CHANGEMENT_CONSIGNE,
    "vent": VENT_DE_FACE,
}
MS_VERS_KMH = 3.6

# Dessin de la scène (en mètres, la voiture reste au centre et la route défile)
DEMI_LARGEUR_SCENE_M = 14.0
EXAGERATION_PENTE = 4          # 5 % = 2,9° : trop faible pour être vu, on l'exagère
RAYON_ROUE_M = 0.33
POSITION_ROUES_M = (-1.4, 1.4)
PERIODE_MARQUAGE_M = 8.0
LONGUEUR_MARQUAGE_M = 4.0
NOMBRE_FILETS_VENT = 10

# Animation
INTERVALLE_IMAGES_MS = 40      # environ 25 images par seconde à l'écran
PAS_MAX_PAR_IMAGE_S = 0.2      # si l'ordinateur rame, on ne saute pas plus de 0,2 s
GIF_DUREE_S = 40.0
GIF_PAS_PAR_IMAGE_S = 0.2
GIF_IMAGES_PAR_SECONDE = 10    # 0,2 s simulée par image à 10 images/s : lecture × 2


# ---------------------------------------------------------------------------
# Scène : la voiture sur la route
# ---------------------------------------------------------------------------

class Scene:
    """Dessine la route, la voiture et le vent, et les met à jour à chaque image."""

    def __init__(self, axe):
        self.axe = axe
        axe.set_xlim(-DEMI_LARGEUR_SCENE_M, DEMI_LARGEUR_SCENE_M)
        axe.set_ylim(-4.5, 5.5)
        axe.set_aspect("equal")
        axe.axis("off")
        axe.add_patch(Rectangle((-30, -10), 60, 20, color="#dbeafe", zorder=0))   # ciel

        self.sol = Rectangle((-60, -12), 120, 12, color="#86a36b", zorder=1)
        self.route = Rectangle((-60, -1.0), 120, 1.0, color="#555555", zorder=2)
        self.marquages, = axe.plot([], [], color="white", linewidth=3, zorder=3)
        self.carrosserie = Rectangle((-2.2, 0.35), 4.4, 0.75, color="#d62728", zorder=5)
        self.habitacle = Polygon([(-1.3, 1.1), (-0.8, 1.7), (0.9, 1.7), (1.5, 1.1)],
                                 closed=True, color="#a51d1d", zorder=5)
        self.vitre = Polygon([(-1.0, 1.15), (-0.65, 1.6), (0.75, 1.6), (1.2, 1.15)],
                             closed=True, color="#bfdbfe", zorder=6)
        self.roues = [Circle((x, RAYON_ROUE_M), RAYON_ROUE_M, color="#222222", zorder=7)
                      for x in POSITION_ROUES_M]
        self.rayons = [axe.plot([], [], color="#bbbbbb", linewidth=2, zorder=8)[0]
                       for _ in POSITION_ROUES_M]
        self.filets_vent = [axe.plot([], [], color="#2563eb", linewidth=2, alpha=0.7,
                                     zorder=9)[0] for _ in range(NOMBRE_FILETS_VENT)]
        self.positions_vent = [(-DEMI_LARGEUR_SCENE_M + i * 2 * DEMI_LARGEUR_SCENE_M
                                / NOMBRE_FILETS_VENT, 0.5 + (i * 7 % 10) * 0.4)
                               for i in range(NOMBRE_FILETS_VENT)]
        self.texte_pente = axe.text(-13.5, 4.8, "", fontsize=10, zorder=10)
        self.texte_vent = axe.text(13.5, 4.8, "", fontsize=10, color="#2563eb",
                                   ha="right", zorder=10)

        for element in (self.sol, self.route, self.carrosserie, self.habitacle,
                        self.vitre, *self.roues):
            axe.add_patch(element)
        self.elements_inclines = [self.sol, self.route, self.marquages, self.carrosserie,
                                  self.habitacle, self.vitre, *self.roues, *self.rayons]

    def mettre_a_jour(self, position, pente, vitesse, vent, dt_image):
        angle = math.atan(pente) * EXAGERATION_PENTE
        inclinaison = Affine2D().rotate(angle) + self.axe.transData
        for element in self.elements_inclines:
            element.set_transform(inclinaison)

        self._dessiner_marquages(position)
        self._dessiner_rayons(position)
        self._dessiner_vent(vitesse, vent, dt_image)

        self.texte_pente.set_text(
            f"Pente : {pente * 100:.0f} %" + (f"  (inclinaison exagérée × {EXAGERATION_PENTE})"
                                               if pente else ""))
        self.texte_vent.set_text(f"Vent de face : {vent * MS_VERS_KMH:.0f} km/h ←" if vent else "")

    def _dessiner_marquages(self, position):
        """Tirets blancs qui défilent vers la gauche à la vitesse de la voiture."""
        decalage = position % PERIODE_MARQUAGE_M
        xs, ys = [], []
        debut = -3 * DEMI_LARGEUR_SCENE_M - decalage
        while debut < 3 * DEMI_LARGEUR_SCENE_M:
            xs += [debut, debut + LONGUEUR_MARQUAGE_M, math.nan]
            ys += [-0.5, -0.5, math.nan]
            debut += PERIODE_MARQUAGE_M
        self.marquages.set_data(xs, ys)

    def _dessiner_rayons(self, position):
        """Les roues tournent : angle = distance parcourue / rayon."""
        angle_roue = -position / RAYON_ROUE_M
        for rayon, x_centre in zip(self.rayons, POSITION_ROUES_M):
            dx, dy = RAYON_ROUE_M * math.cos(angle_roue), RAYON_ROUE_M * math.sin(angle_roue)
            rayon.set_data([x_centre - dx, x_centre + dx, math.nan, x_centre - dy, x_centre + dy],
                           [RAYON_ROUE_M - dy, RAYON_ROUE_M + dy, math.nan,
                            RAYON_ROUE_M + dx, RAYON_ROUE_M - dx])

    def _dessiner_vent(self, vitesse, vent, dt_image):
        """Filets d'air qui arrivent de face, à la vitesse relative air / voiture."""
        if vent <= 0:
            for filet in self.filets_vent:
                filet.set_data([], [])
            return
        deplacement = (vitesse + vent) * dt_image
        longueur = 0.8 + vent * 0.08
        largeur_boucle = 2 * DEMI_LARGEUR_SCENE_M + longueur
        for i, (filet, (x, y)) in enumerate(zip(self.filets_vent, self.positions_vent)):
            # Un filet sorti à gauche réapparaît à droite (modulo la largeur de la scène)
            x = (x - deplacement + DEMI_LARGEUR_SCENE_M + longueur) % largeur_boucle \
                - DEMI_LARGEUR_SCENE_M - longueur
            self.positions_vent[i] = (x, y)
            filet.set_data([x, x + longueur], [y, y])


# ---------------------------------------------------------------------------
# Tableau de bord
# ---------------------------------------------------------------------------

class TableauDeBord:
    """Affiche les données du véhicule en texte et une jauge de force moteur."""

    def __init__(self, axe, force_max):
        self.force_max = force_max
        axe.axis("off")
        axe.set_xlim(0, 1)
        axe.set_ylim(0, 1)
        axe.set_title("Tableau de bord", fontweight="bold")
        self.texte = axe.text(0.02, 0.97, "", family="monospace", fontsize=10, va="top")
        axe.text(0.02, 0.13, "Force moteur", fontsize=9)
        axe.add_patch(Rectangle((0.02, 0.03), 0.96, 0.08, fill=False, linewidth=1.5))
        self.jauge = Rectangle((0.02, 0.03), 0.0, 0.08, color="#16a34a")
        axe.add_patch(self.jauge)

    def mettre_a_jour(self, simulation, params, mode_pause):
        consigne, pente, vent = simulation.conditions()
        vitesse = simulation.vitesse
        force = simulation.force_appliquee

        lignes = [
            f"Temps          {simulation.temps:7.1f} s",
            "",
            f"Consigne       {consigne * MS_VERS_KMH:7.1f} km/h",
            f"Vitesse        {vitesse * MS_VERS_KMH:7.2f} km/h",
            f"Erreur         {(consigne - vitesse) * MS_VERS_KMH:+7.2f} km/h",
            "",
            f"Force moteur   {force:7.0f} N",
            f"  aéro         {force_aero(vitesse, vent, params):7.0f} N",
            f"  roulement    {force_roulement(vitesse, pente, params):7.0f} N",
            f"  pente        {force_pente(pente, params):7.0f} N",
            "",
            f"Pente          {pente * 100:7.1f} %",
            f"Vent de face   {vent * MS_VERS_KMH:7.0f} km/h",
            f"Distance       {simulation.position / 1000:7.3f} km",
        ]
        if mode_pause:
            lignes += ["", "   ⏸  PAUSE (espace)"]
        self.texte.set_text("\n".join(lignes))

        part = min(max(force / self.force_max, 0.0), 1.0)
        self.jauge.set_width(0.96 * part)
        self.jauge.set_color("#dc2626" if part >= 0.999 else "#16a34a")   # rouge = saturé


# ---------------------------------------------------------------------------
# Courbes en temps réel
# ---------------------------------------------------------------------------

class Courbes:
    """Courbes de vitesse et de force qui se dessinent au fil de la simulation."""

    def __init__(self, axe_vitesse, axe_force, apercu, params, nom_correcteur):
        temps, vitesses, consignes, forces = apercu
        axe_vitesse.plot(temps, consignes * MS_VERS_KMH, "k--", label="Consigne")
        self.vitesse, = axe_vitesse.plot([], [], color="tab:blue", linewidth=2,
                                         label=f"Vitesse ({nom_correcteur})")
        axe_vitesse.set_xlim(0, temps[-1])
        marge = 0.1 * (vitesses.max() - vitesses.min()) + 0.3
        axe_vitesse.set_ylim(min(vitesses.min(), consignes.min()) * MS_VERS_KMH - marge * 3.6,
                             max(vitesses.max(), consignes.max()) * MS_VERS_KMH + marge * 3.6)
        axe_vitesse.set_ylabel("Vitesse (km/h)")
        axe_vitesse.set_xlabel("Temps (s)")
        axe_vitesse.grid(True)
        axe_vitesse.legend(loc="lower right")

        self.force, = axe_force.plot([], [], color="tab:red", linewidth=2)
        axe_force.axhline(params["force_moteur_max_N"], color="tab:red", linestyle=":",
                          label="Force max")
        axe_force.set_xlim(0, temps[-1])
        axe_force.set_ylim(-100, params["force_moteur_max_N"] * 1.1)
        axe_force.set_ylabel("Force moteur (N)")
        axe_force.set_xlabel("Temps (s)")
        axe_force.grid(True)
        axe_force.legend(loc="upper right")

        self.historique_temps, self.historique_vitesses, self.historique_forces = [], [], []

    def ajouter(self, simulation):
        self.historique_temps.append(simulation.temps)
        self.historique_vitesses.append(simulation.vitesse * MS_VERS_KMH)
        self.historique_forces.append(simulation.force_appliquee)

    def mettre_a_jour(self):
        self.vitesse.set_data(self.historique_temps, self.historique_vitesses)
        self.force.set_data(self.historique_temps, self.historique_forces)


# ---------------------------------------------------------------------------
# Animation
# ---------------------------------------------------------------------------

class Visualisation:
    """Assemble la scène, le tableau de bord et les courbes, et fait avancer la simulation."""

    def __init__(self, scenario, nom_correcteur, vitesse_lecture):
        self.params = charger_config("config_vehicule.json")
        reglages = charger_config("config_regulateur.json")
        gains = reglages["reglage_manuel"][nom_correcteur]
        dt = reglages["pas_temps_s"]

        # Simulation complète à l'avance, uniquement pour fixer les échelles des graphiques
        apercu = simuler_regulation(self.params, creer_pid(gains, self.params), scenario, dt)
        self.simulation = SimulationRegulation(self.params, creer_pid(gains, self.params),
                                               scenario, dt)
        self.vitesse_lecture = vitesse_lecture
        self.en_pause = False
        self.instant_precedent = None

        self.figure = plt.figure(figsize=(14, 8))
        grille = self.figure.add_gridspec(2, 3, height_ratios=[1.1, 1],
                                          width_ratios=[1, 1, 0.75])
        self.scene = Scene(self.figure.add_subplot(grille[0, 0:2]))
        self.tableau = TableauDeBord(self.figure.add_subplot(grille[0, 2]),
                                     self.params["force_moteur_max_N"])
        self.courbes = Courbes(self.figure.add_subplot(grille[1, 0:2]),
                               self.figure.add_subplot(grille[1, 2]),
                               apercu, self.params, nom_correcteur)
        self.figure.suptitle(f"Régulateur de vitesse : {scenario.nom} ({nom_correcteur})",
                             fontsize=14, fontweight="bold")
        self.figure.tight_layout()
        self.figure.canvas.mpl_connect("key_press_event", self._touche)
        self.courbes.ajouter(self.simulation)

    def _touche(self, evenement):
        if evenement.key == " ":
            self.en_pause = not self.en_pause

    def _duree_a_simuler(self):
        """En direct : on simule le temps réellement écoulé, pour rester en temps réel."""
        maintenant = time.perf_counter()
        ecoule = 0.0 if self.instant_precedent is None else maintenant - self.instant_precedent
        self.instant_precedent = maintenant
        if self.en_pause:
            return 0.0
        return min(ecoule, PAS_MAX_PAR_IMAGE_S) * self.vitesse_lecture

    def avancer_de(self, duree):
        nombre_pas = int(round(duree / self.simulation.dt))
        for _ in range(nombre_pas):
            if self.simulation.est_terminee():
                break
            self.simulation.avancer()
            self.courbes.ajouter(self.simulation)
        return nombre_pas * self.simulation.dt

    def dessiner(self, duree_simulee):
        _, pente, vent = self.simulation.conditions()
        self.scene.mettre_a_jour(self.simulation.position, pente, self.simulation.vitesse,
                                 vent, duree_simulee)
        self.tableau.mettre_a_jour(self.simulation, self.params, self.en_pause)
        self.courbes.mettre_a_jour()

    def image_en_direct(self, _numero):
        self.dessiner(self.avancer_de(self._duree_a_simuler()))

    def image_du_gif(self, _numero):
        self.dessiner(self.avancer_de(GIF_PAS_PAR_IMAGE_S))

    def afficher(self):
        self.animation = FuncAnimation(self.figure, self.image_en_direct,
                                       interval=INTERVALLE_IMAGES_MS, cache_frame_data=False)
        plt.show()

    def enregistrer_gif(self, chemin):
        duree = min(GIF_DUREE_S, self.simulation.scenario.duree)
        nombre_images = int(duree / GIF_PAS_PAR_IMAGE_S) + 1
        animation = FuncAnimation(self.figure, self.image_du_gif, frames=nombre_images)
        animation.save(chemin, writer=PillowWriter(fps=GIF_IMAGES_PAR_SECONDE), dpi=70)
        plt.close(self.figure)
        print(f"Animation enregistrée dans {chemin}")


def lire_arguments():
    analyseur = argparse.ArgumentParser(description="Visualisation animée du régulateur.")
    analyseur.add_argument("scenario", nargs="?", default="montee", choices=SCENARIOS)
    analyseur.add_argument("--correcteur", default="PID", choices=["P", "PI", "PID"])
    analyseur.add_argument("--lecture", type=float, default=1.0,
                           help="vitesse de lecture (2 = deux fois plus vite)")
    analyseur.add_argument("--gif", metavar="FICHIER", help="enregistre un GIF au lieu d'afficher")
    return analyseur.parse_args()


def main():
    arguments = lire_arguments()
    if not arguments.gif and matplotlib.get_backend().lower() == "agg":
        print("Impossible d'ouvrir une fenêtre : matplotlib n'a pas d'affichage graphique.\n"
              "Installe Tkinter avec :  sudo apt install python3-tk")
        sys.exit(1)

    visualisation = Visualisation(SCENARIOS[arguments.scenario], arguments.correcteur,
                                  arguments.lecture)
    if arguments.gif:
        visualisation.enregistrer_gif(arguments.gif)
    else:
        visualisation.afficher()


if __name__ == "__main__":
    main()
