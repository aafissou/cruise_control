"""
Crée le GIF animé de la simulation (livrable du cahier des charges).

Scénario affiché : montée de 5 % à 90 km/h avec le PID manuel.
En haut la vitesse, en bas la force moteur : on voit le PID augmenter la force
quand la pente arrive, puis la vitesse revenir à la consigne.

Lancement : python animation.py   (crée simulation.gif)
"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

from main import creer_pid  # noqa: E402
from scenarios import MONTEE, simuler_regulation  # noqa: E402
from vehicule import charger_config  # noqa: E402

FICHIER_GIF = "simulation.gif"
DUREE_AFFICHEE_S = 40.0
IMAGES_PAR_SECONDE = 20
PAS_ENTRE_IMAGES = 25        # une image toutes les 25 itérations (0,25 s simulées)
MS_VERS_KMH = 3.6


def main():
    params = charger_config("config_vehicule.json")
    reglages = charger_config("config_regulateur.json")
    dt = reglages["pas_temps_s"]

    correcteur = creer_pid(reglages["reglage_manuel"]["PID"], params)
    temps, vitesses, consignes, forces = simuler_regulation(params, correcteur, MONTEE, dt)
    garder = temps <= DUREE_AFFICHEE_S
    temps, vitesses, consignes, forces = (temps[garder], vitesses[garder] * MS_VERS_KMH,
                                          consignes[garder] * MS_VERS_KMH, forces[garder])

    figure, (axe_vitesse, axe_force) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    axe_vitesse.plot(temps, consignes, "k--", label="Consigne")
    courbe_vitesse, = axe_vitesse.plot([], [], color="tab:blue", label="Vitesse")
    courbe_force, = axe_force.plot([], [], color="tab:red")
    axe_vitesse.axvline(MONTEE.instant_evenement, color="gray", linestyle=":")
    axe_force.axvline(MONTEE.instant_evenement, color="gray", linestyle=":")

    axe_vitesse.set_xlim(0, DUREE_AFFICHEE_S)
    axe_vitesse.set_ylim(vitesses.min() - 0.3, vitesses.max() + 0.3)
    axe_force.set_ylim(0, forces.max() * 1.15)
    axe_vitesse.set_ylabel("Vitesse (km/h)")
    axe_force.set_ylabel("Force moteur (N)")
    axe_force.set_xlabel("Temps (s)")
    axe_vitesse.set_title("Régulateur PID : arrivée d'une montée de 5 % à t = 10 s")
    axe_vitesse.legend(loc="lower right")
    axe_vitesse.grid(True)
    axe_force.grid(True)
    figure.tight_layout()

    def dessiner(numero_image):
        fin = numero_image * PAS_ENTRE_IMAGES + 1
        courbe_vitesse.set_data(temps[:fin], vitesses[:fin])
        courbe_force.set_data(temps[:fin], forces[:fin])
        return courbe_vitesse, courbe_force

    nombre_images = len(temps) // PAS_ENTRE_IMAGES + 1
    animation = FuncAnimation(figure, dessiner, frames=nombre_images, blit=True)
    animation.save(FICHIER_GIF, writer=PillowWriter(fps=IMAGES_PAR_SECONDE), dpi=80)
    plt.close(figure)
    print(f"Animation enregistrée dans {FICHIER_GIF}")


if __name__ == "__main__":
    main()
