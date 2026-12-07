# Cahier des charges : Régulateur de vitesse (cruise control) simulé

## 1. Objectif
Simuler un véhicule et concevoir un régulateur de vitesse PID qui maintient la vitesse voulue malgré les perturbations (pente, vent).

## 2. Contexte et intérêt portfolio
Montre : modélisation physique, automatique (PID), Python, analyse de résultats. Lien direct avec l'automobile.

## 3. Périmètre
Inclus : modèle de véhicule, correcteur PID, scénarios de test, graphiques, indicateurs chiffrés.
Exclus : matériel, interface graphique complexe.

## 4. Technologies
Python 3.10+, numpy, matplotlib, pytest, Git/GitHub.

## 5. Exigences fonctionnelles
- F1. Modèle : m·dv/dt = F_moteur − F_aéro − F_roulement − F_pente.
- F2. Paramètres du véhicule dans un fichier de configuration (masse, Cd, surface, etc.).
- F3. Correcteur PID avec saturation de la force moteur et anti-windup.
- F4. Scénarios : démarrage à 0 km/h, montée en pente de 5 %, changement de consigne, vent de face.
- F5. Comparaison P, PI, PID sur un même graphique.
- F6. Indicateurs : erreur statique, dépassement (%), temps de réponse à 5 %.
- F7. Réglage des gains par une méthode (Ziegler-Nichols) en plus du réglage manuel.

## 6. Exigences non fonctionnelles
Code commenté, structuré en modules (`vehicule.py`, `pid.py`, `scenarios.py`, `main.py`), tests automatiques, lancement en une commande.

## 7. Livrables
Code sur GitHub, `resultat.png`, README avec tableau de résultats, courte vidéo ou GIF de la simulation.

## 8. Étapes
1. Modèle du véhicule seul (vitesse sans régulation). 2. PID simple. 3. Saturation et anti-windup. 4. Scénarios. 5. Indicateurs et graphiques. 6. Réglage Ziegler-Nichols. 7. Tests et README.

## 9. Critères de réussite
Erreur statique < 0,1 km/h en pente. Dépassement < 5 % sur un changement de consigne. Tests au vert.

## 10. Pistes d'extension
Bruit de capteur, retard de mesure, version C, affichage animé.
