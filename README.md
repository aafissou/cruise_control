# Régulateur de vitesse (cruise control) simulé

Simulation d'un véhicule et d'un régulateur de vitesse PID qui maintient la vitesse
demandée malgré les perturbations (pente, vent de face). Projet Python : modélisation
physique, automatique (PID, saturation, anti-windup, Ziegler-Nichols) et analyse de résultats.

![Résultats : comparaison P, PI, PID](resultat.png)

## Lancement

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

python main.py          # simulations, tableau des indicateurs, resultat.png et comparaison_reglages.png
python -m pytest        # 56 tests automatiques
python visualisation.py # visualisation animée en temps réel
```

## Modèle du véhicule

Bilan des forces sur le véhicule (deuxième loi de Newton) :

```
m · dv/dt = F_moteur − F_aéro − F_roulement − F_pente
```

| Force | Formule | Remarque |
|---|---|---|
| Aérodynamique | ½ · ρ · Cd · A · (v + v_vent)² | vent de face compté positif |
| Roulement | Crr · m · g · cos θ | nulle à l'arrêt (la voiture ne recule pas) |
| Pente | m · g · sin θ | θ = arctan(pente), 5 % → 0,05 |

- Intégration par la **méthode d'Euler explicite**, pas de 0,01 s.
- Force moteur **limitée entre 0 et 4000 N** (le régulateur n'actionne pas les freins).
- **Retard moteur de 0,5 s** entre la force demandée et la force appliquée
  (injection, turbo, transmission). Voir la partie Ziegler-Nichols pour la raison.

Tous les paramètres sont dans [`config_vehicule.json`](config_vehicule.json) :
masse 1200 kg, Cd 0,30, surface frontale 2,2 m², Crr 0,012.

## Correcteur PID

[`pid.py`](pid.py) : F = Kp·e + Ki·∫e dt + Kd·(dérivée), avec e = consigne − vitesse.

- **Saturation** de la force entre les limites du moteur.
- **Anti-windup par intégration conditionnelle** : quand la force est saturée et que
  l'erreur pousse dans le même sens, l'intégrale est gelée. Sans cela, au démarrage
  de 0 à 90 km/h, la voiture monte jusqu'à 103 km/h ; avec, elle ne dépasse pas.
- **Dérivée calculée sur la mesure** et non sur l'erreur, pour éviter un pic de force
  quand la consigne change brutalement.
- Démarrage **en régime établi** : quand la voiture part déjà lancée à 90 km/h,
  l'intégrale est initialisée pour fournir exactement la force d'équilibre.

## Scénarios

| Scénario | Description |
|---|---|
| Démarrage | de 0 à 90 km/h sur le plat |
| Montée | à 90 km/h, une pente de 5 % commence à t = 10 s |
| Changement de consigne | de 90 à 110 km/h à t = 10 s |
| Vent de face | à 90 km/h, vent de face de 50 km/h à partir de t = 10 s |

## Indicateurs

- **Erreur statique** : écart moyen entre consigne et vitesse sur les 2 dernières secondes.
- **Dépassement** : (pic − consigne finale) / amplitude du changement, en %.
- **Temps de réponse à 5 %** : temps après lequel la vitesse reste à ±5 % de l'amplitude
  du changement autour de la consigne finale.
- **Écart maximal** : plus grande chute de vitesse pendant une perturbation.

Le dépassement et le temps de réponse n'ont de sens que si la consigne change (« — » sinon) ;
l'écart maximal seulement si elle reste fixe.

## Résultats : réglage manuel

| Correcteur | Kp | Ki | Kd |
|---|---|---|---|
| P | 1200 | 0 | 0 |
| PI | 1200 | 80 | 0 |
| PID | 2000 | 150 | 500 |

| Scénario | Correcteur | Erreur statique (km/h) | Dépassement (%) | Temps de réponse 5 % (s) | Écart max (km/h) |
|---|---|---|---|---|---|
| Démarrage de 0 à 90 km/h | P | 1.162 | 0.00 | 8.06 | — |
| Démarrage de 0 à 90 km/h | PI | 0.023 | 0.00 | 8.06 | — |
| Démarrage de 0 à 90 km/h | PID | 0.006 | 0.00 | 8.04 | — |
| Montée de 5 % à 90 km/h | P | 2.897 | — | — | 2.97 |
| Montée de 5 % à 90 km/h | PI | 0.007 | — | — | 1.78 |
| Montée de 5 % à 90 km/h | PID | 0.002 | — | — | 1.06 |
| Consigne de 90 à 110 km/h | P | 1.525 | 0.00 | ∞ | — |
| Consigne de 90 à 110 km/h | PI | 0.000 | 2.17 | 2.46 | — |
| Consigne de 90 à 110 km/h | PID | 0.003 | 0.54 | 2.41 | — |
| Vent de face de 50 km/h à 90 km/h | P | 2.201 | — | — | 2.25 |
| Vent de face de 50 km/h à 90 km/h | PI | 0.005 | — | — | 1.08 |
| Vent de face de 50 km/h à 90 km/h | PID | 0.001 | — | — | 0.65 |

**Analyse**

- Le **P seul** garde une erreur statique (2,9 km/h en montée) : il faut une erreur pour
  produire une force. Au changement de consigne, il ne rentre jamais dans la bande des 5 % (∞).
- Le **terme intégral** annule l'erreur statique : PI et PID respectent les critères.
- Le **terme dérivé** apporte de l'anticipation grâce au retard moteur : le PID réduit la
  chute de vitesse en montée (1,06 km/h contre 1,78 km/h pour le PI) et le dépassement.
- Le **démarrage** dure environ 8 s quel que soit le correcteur : la force est saturée à
  4000 N pendant presque toute l'accélération, c'est le moteur qui limite.

## Réglage par Ziegler-Nichols

Méthode en boucle fermée (« méthode du pompage ») dans [`reglage.py`](reglage.py) :
un correcteur P seul est simulé autour de 90 km/h, et Kp est cherché par dichotomie
jusqu'à obtenir une oscillation entretenue.

> **Pourquoi un retard moteur ?** Sans retard, le véhicule est un système du premier ordre :
> en P seul il n'oscille jamais, quel que soit Kp, et la méthode ne peut pas s'appliquer.
> Le retard de 0,5 s rend l'oscillation possible.

Résultat : **Ku = 3745 N/(m/s)** et **Tu = 2,01 s**, ce qui concorde avec le calcul théorique
sur le modèle linéarisé (ω ≈ π / (2 × 0,5) ≈ 3,1 rad/s, Ku ≈ m·ω ≈ 3770, Tu ≈ 2 s).

| Correcteur | Kp | Ki | Kd |
|---|---|---|---|
| P | 1872.5 | 0 | 0 |
| PI | 1685.2 | 1004.3 | 0 |
| PID | 2247.0 | 2231.8 | 565.6 |

![Comparaison réglage manuel et Ziegler-Nichols](comparaison_reglages.png)

| Scénario | Correcteur | Erreur statique (km/h) | Dépassement (%) | Temps de réponse 5 % (s) | Écart max (km/h) |
|---|---|---|---|---|---|
| Démarrage de 0 à 90 km/h | PID manuel | 0.006 | 0.00 | 8.04 | — |
| Démarrage de 0 à 90 km/h | PID Ziegler-Nichols | 0.000 | 3.08 | 8.04 | — |
| Montée de 5 % à 90 km/h | PID manuel | 0.002 | — | — | 1.06 |
| Montée de 5 % à 90 km/h | PID Ziegler-Nichols | 0.000 | — | — | 1.01 |
| Consigne de 90 à 110 km/h | PID manuel | 0.003 | 0.54 | 2.41 | — |
| Consigne de 90 à 110 km/h | PID Ziegler-Nichols | 0.000 | 13.62 | 4.42 | — |
| Vent de face de 50 km/h à 90 km/h | PID manuel | 0.001 | — | — | 0.65 |
| Vent de face de 50 km/h à 90 km/h | PID Ziegler-Nichols | 0.000 | — | — | 0.61 |

**Analyse** : comme souvent, Ziegler-Nichols donne un réglage **agressif**. Son gain intégral
élevé rejette les perturbations beaucoup plus vite (retour à la consigne en environ 5 s contre
environ 50 s pour le réglage manuel), mais il dépasse de **13,6 %** au changement de consigne,
au-delà du critère de 5 %. Le réglage manuel est plus doux et respecte tous les critères ;
un compromis entre les deux serait une amélioration possible.

## Critères de réussite du cahier des charges

| Critère | Exigé | Obtenu (PID manuel) | |
|---|---|---|---|
| Erreur statique en pente | < 0,1 km/h | 0,002 km/h | ✅ |
| Dépassement au changement de consigne | < 5 % | 0,54 % | ✅ |
| Tests automatiques | au vert | 56 tests passent | ✅ |

Ces critères sont vérifiés automatiquement dans [`tests/test_criteres.py`](tests/test_criteres.py).

## Visualisation animée

![Animation : arrivée d'une montée de 5 %](simulation.gif)

[`visualisation.py`](visualisation.py) rejoue un scénario en temps réel :

- **le véhicule** sur la route : roues qui tournent, marquages qui défilent à la vitesse
  de la voiture, route qui s'incline dans la montée (inclinaison exagérée × 4 pour être
  visible), filets d'air quand le vent souffle ;
- **le tableau de bord** : vitesse, consigne, erreur, force moteur et détail des forces
  résistantes (aéro, roulement, pente), pente, vent, distance parcourue, jauge de force
  qui passe au rouge quand le moteur est saturé ;
- **les courbes** de vitesse et de force qui se tracent au fil du temps.

```bash
python visualisation.py                        # montée de 5 % avec le PID
python visualisation.py vent --correcteur P    # scénarios : demarrage, montee, consigne, vent
python visualisation.py consigne --lecture 2   # lecture deux fois plus rapide
python visualisation.py montee --gif simulation.gif   # enregistre le GIF ci-dessus
```

Touche **espace** : pause / reprise. L'affichage en fenêtre nécessite Tkinter
(`sudo apt install python3-tk` sous Ubuntu).

## Structure du projet

```
├── config_vehicule.json    paramètres du véhicule (masse, Cd, surface, Crr, limites et retard du moteur)
├── config_regulateur.json  pas de temps et gains du réglage manuel
├── vehicule.py             modèle physique : forces, accélération, pas d'Euler
├── pid.py                  correcteur PID avec saturation et anti-windup
├── scenarios.py            les 4 scénarios et la simulation en boucle fermée
├── indicateurs.py          erreur statique, dépassement, temps de réponse, écart max
├── reglage.py              méthode de Ziegler-Nichols
├── main.py                 point d'entrée : simulations, tableaux et graphiques
├── visualisation.py        visualisation animée en temps réel (et création du GIF)
└── tests/                  tests pytest (un fichier par module + critères du cahier des charges)
```

## Limites et pistes d'amélioration

- Capteur de vitesse parfait : pas de bruit ni de retard de mesure.
- Pas de freinage : le régulateur ne peut pas ralentir activement (force minimale 0 N),
  donc les descentes ne sont pas régulées.
- Pistes prévues par le cahier des charges : bruit de capteur, retard de mesure,
  version en C (l'affichage animé est fait).

## Réalisation

Projet réalisé avec l'assistance de **Claude Code** (assistant de programmation IA d'Anthropic),
que j'ai utilisé comme un développeur à qui l'on confie des tâches précises.

### Ma contribution : pilotage du projet

- **Choix du sujet et cahier des charges** : régulateur de vitesse automobile, avec des
  exigences fonctionnelles (modèle physique, PID, anti-windup, scénarios, Ziegler-Nichols)
  et des critères de réussite chiffrés (erreur statique < 0,1 km/h, dépassement < 5 %).
- **Méthode de travail** : j'ai imposé un développement **incrémental**, une fonctionnalité
  à la fois, chacune testée puis versionnée. Quand la première proposition (une branche Git
  par étape, plusieurs fichiers d'un coup) ne me convenait pas, je l'ai fait annuler pour
  repartir pas à pas avec un historique linéaire et lisible.
- **Validation de l'étape 1 fonction par fonction** (forces, accélération, intégration),
  chaque fonction étant commitée séparément avec ses tests.
- **Gestion de version** : commits de l'étape 1 (modèle du véhicule) réalisés par moi,
  publication sur GitHub, résolution d'un conflit entre le dépôt local et le dépôt distant
  (`git pull --rebase`).

### Contribution de Claude Code : réalisation technique

- Écriture du code Python et des tests, y compris le modèle physique et le correcteur PID.
- Propositions techniques que j'ai validées : retard moteur pour rendre Ziegler-Nichols
  applicable, anti-windup par intégration conditionnelle, dérivée sur la mesure.
- Rédaction de ce README à partir des résultats des simulations.
