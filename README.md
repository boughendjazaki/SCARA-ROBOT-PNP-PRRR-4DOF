# Robot SCARA 4 DDL (PRRR) Pick-and-Place

Conception, modélisation, commande et simulation d'un bras manipulateur **SCARA à 4 DDL (architecture PRRR)** à faible coût dédié aux opérations de *pick-and-place* de pièces légères (jusqu'à 500 g en simulation), avec un prototype physique potentiel prévu prochainement.

Le projet suit une approche d'ingénierie progressive : validation complète sous **MATLAB / Simulink / Simscape Multibody**, avec une architecture logicielle pensée pour s'interfacer ensuite avec un prototype physique bas coût piloté par **un microcontrolleur** (moteurs pas à pas NEMA 17, 28BYJ-48 et préhenseur MG90S).

---

**Structure cinématique :** PRRR avec axe prismatique vertical Z à la base (d), épaule (θ2), coude (θ3) et poignet (θ4), avec segments l ≈ 150 mm et 2 ≈ 150 mm (espace de travail R ≈ 300 mm, Z ≈ 100 mm).
- **Modélisation & Commande :**
  - Modèles géométriques direct et inverse analytiques (configurations coude à droite / coude à gauche).
  - Génération de trajectoires point à point (profils polynomiaux / trapézoïdaux) et interpolations cartésiennes.
  - Modèle dynamique analytique 2R plan et modèle multi-corps sous **Simscape Multibody**.
  - Commande articulaire **PID** et loi avancée par **couple calculé** (en simulation), encadrées par un superviseur à états (**Stateflow**) et des fonctions de sécurité (arrêt d'urgence, butées logicielles).

## Structure du Dépôt
**Kinematics and trajectory**   /Paramètres, cinématique directe/inverse (FK/IK) et trajectoires.

**Inertia and PID** /Modèle d'inertie, synthèse PID et tests indiciels mono-articulaires.

**Simscape tests** /construction et validation du modèle Simscape Multibody.

**README.md**

**journal.md**


## Critères de Validation Cibles (Simulation)

| Critère | Cible en simulation |
| :--- | :---: |
| **Erreur de position statique** | ≤ 0,5 mm |
| **Erreur de suivi de trajectoire (RMS)** | ≤ 1 mm |
| **Répétabilité** | ≤ ±0,3 mm |
| **Temps de cycle (pick-and-place)** | ≤ 6 s |
| **Charge utile** | 500 g |
| **Espace de travail** | R ≈ 300 mm, Z ≈ 100 mm |

---
