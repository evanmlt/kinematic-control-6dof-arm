# Kinematic control of a 6-DOF robotic arm

[English](#english) | [Français](#français)

<img src="docs/images/coppeliasim_robot.png" alt="Robot in CoppeliaSim" width="320">

## English

School project, September to November 2025 (4th year of engineering school, MEA).

Full study of a 6-axis manipulator (Robotis-H), from geometric modelling to Cartesian kinematic control, implemented in MATLAB and validated in real time in CoppeliaSim (V-REP) through the legacy remote API.

### Objectives

- Build the forward geometric model (modified Denavit-Hartenberg) and visualise the arm in MATLAB.
- Generate joint trajectories with a trapezoidal velocity profile and a 5th-order polynomial, respecting joint velocity and acceleration limits.
- Implement a kinematic controller in position and orientation, based on the Jacobian, to follow a Cartesian path.
- Validate every step in simulation: the end goal is to draw a straight line on the floor with a pen held vertically.

### What I did

| Step | Content | Entry point |
|---|---|---|
| Forward model | DH parameters, `T0->6`, offsets between the DH frames and the simulator frames (pen holder, pen tip) | `src/MGD.m`, `src/maintestMGD.m` |
| Visualisation | Frames and links plotted in 3D from any configuration `q` | `src/afficher_robot.m`, `src/maintestaffichage.m` |
| Trapezoidal law | Acceleration, constant velocity and deceleration phases per joint | `src/CalculeTrapeze.m`, `src/CalculeQ.m`, `src/maincoppeliatrapeze.m` |
| Polynomial law | 5th-order polynomial with zero velocity and acceleration at both ends, position, velocity and acceleration | `src/CalculePolyParam.m`, `src/CalculeQPolynomiale.m`, `src/maincoppeliapolynomiale.m` |
| Kinematic control | Jacobian, position error and orientation error, linear interpolation of the target | `src/jacobienne.m`, `src/maincoppeliacinematique.m` |

![Kinematic control loop](docs/images/kinematic_control_diagram.png)

### Results

- The forward model matches the simulator pose for every configuration tested.
- Both trajectory laws reach the target configuration in the requested time. The trapezoidal profile is clearly visible in MATLAB; in CoppeliaSim it is smoothed because the simulated motors cannot reach the target velocity instantly.
- The kinematic controller places the pen vertically and draws a line on the floor. The path drifts after a while, most likely because of how the orientation error is integrated. This is the main point I would work on next.

| Trapezoidal profile (velocity, acceleration) | Line drawn by the robot |
|---|---|
| ![Trapezoidal profile](docs/images/trapezoidal_profile.png) | ![Drawing](docs/images/drawing_line.png) |

The full report (in French) is in [docs/rapport-projet.pdf](docs/rapport-projet.pdf).

### Running it

1. Open the Robotis-H scene in CoppeliaSim and start the simulation (remote API on port 19997 by default).
2. Copy `remoteApi.dll` (Windows) or `remoteApi.so` (Linux) from your CoppeliaSim installation (`programming/legacyRemoteApi`) into `src/`.
3. In MATLAB, run one of the `main*.m` scripts from the `src/` folder.

Tools: MATLAB, CoppeliaSim (V-REP), legacy remote API.

---

## Français

Projet d'école, septembre à novembre 2025 (4e année d'école d'ingénieur, MEA).

Étude complète d'un bras manipulateur 6 axes (Robotis-H), de la modélisation géométrique jusqu'à la commande cinématique dans l'espace opérationnel. Le code est écrit en MATLAB et validé en temps réel dans CoppeliaSim (V-REP) via l'API distante.

### Objectifs

- Établir le modèle géométrique direct (Denavit-Hartenberg modifié) et visualiser le bras sous MATLAB.
- Générer des trajectoires articulaires par loi trapèze et par polynôme de degré 5, en respectant les limites de vitesse et d'accélération.
- Mettre en place une commande cinématique en position et en orientation, basée sur la jacobienne, pour suivre une trajectoire cartésienne.
- Valider chaque étape en simulation, avec comme objectif final de tracer un trait au sol avec un crayon tenu à la verticale.

### Travail réalisé

| Étape | Contenu | Point d'entrée |
|---|---|---|
| Modèle géométrique direct | Paramètres DH, `T0->6`, décalages entre les repères DH et ceux du simulateur (support et pointe du crayon) | `src/MGD.m`, `src/maintestMGD.m` |
| Visualisation | Tracé 3D des repères et des segments pour une configuration `q` | `src/afficher_robot.m`, `src/maintestaffichage.m` |
| Loi trapèze | Phases d'accélération, de vitesse constante et de décélération par articulation | `src/CalculeTrapeze.m`, `src/CalculeQ.m`, `src/maincoppeliatrapeze.m` |
| Loi polynomiale | Polynôme de degré 5, vitesses et accélérations nulles aux extrémités | `src/CalculePolyParam.m`, `src/CalculeQPolynomiale.m`, `src/maincoppeliapolynomiale.m` |
| Commande cinématique | Jacobienne, erreurs de position et d'orientation, interpolation linéaire de la consigne | `src/jacobienne.m`, `src/maincoppeliacinematique.m` |

### Résultats

- Le MGD correspond à la pose du simulateur pour toutes les configurations testées.
- Les deux lois atteignent la configuration finale dans le temps imparti. Le trapèze est bien visible sous MATLAB ; sur CoppeliaSim il est adouci car les moteurs simulés ne peuvent pas atteindre la vitesse cible instantanément.
- La commande cinématique place le crayon à la verticale et trace un trait au sol. La trajectoire dérive au bout d'un certain temps, probablement à cause de l'intégration de l'orientation. C'est le principal point à reprendre.

Le rapport complet est disponible dans [docs/rapport-projet.pdf](docs/rapport-projet.pdf).

### Lancer le projet

1. Ouvrir la scène Robotis-H dans CoppeliaSim et lancer la simulation.
2. Copier `remoteApi.dll` (Windows) ou `remoteApi.so` (Linux) depuis l'installation de CoppeliaSim (`programming/legacyRemoteApi`) dans `src/`.
3. Sous MATLAB, lancer un des scripts `main*.m` depuis le dossier `src/`.

Outils : MATLAB, CoppeliaSim (V-REP), API distante.
