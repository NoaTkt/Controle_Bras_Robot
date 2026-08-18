# Robot — Bras robotique à 5 servomoteurs

## 🗂️ Architecture du projet

```
Robot/
├── arduino/
│   └── controle_5_servos/
│       └── controle_5_servos.ino   <- à uploader sur l'Arduino
└── python/
    ├── controle_webcam.py          <- webcam détecte ton bras -> pilote les servos
    ├── vue_3d_bras.py               <- affiche le bras en 3D temps réel (lecture Arduino)
    └── requirements.txt             <- dépendances Python
```

## ⚙️ Mapping matériel

| Servo      | Pin Arduino | Rôle                          |
|------------|-------------|-------------------------------|
| servo[0]   | 2           | Rotation de la base           |
| servo[1]   | 3           | Épaule                        |
| servo[2]   | 4           | Coude                         |
| servo[3]   | 5           | Poignet                       |
| servo[4]   | 6           | Pince (ouverture/fermeture)   |

| Entrée         | Pin Arduino | Rôle                                  |
|----------------|-------------|----------------------------------------|
| Joystick 1 X   | A0          | servo[0] (base)                        |
| Joystick 1 Y   | A1          | servo[1] (épaule)                      |
| Joystick 2 X   | A2          | servo[2] (coude)                       |
| Joystick 2 Y   | A3          | servo[3] (poignet)                     |
| Bouton 1       | 7           | Ouvre la pince (servo[4])              |
| Bouton 2       | 8           | Ferme la pince (servo[4])              |

## 🔁 Comment tout communique

```
                 ┌─────────────────────┐
   Joysticks --> │                     │
   Boutons    --> │      ARDUINO        │ --(série, 20ms)--> vue_3d_bras.py
                 │  (controle_5_servos) │                    (affichage 3D)
   PC webcam  --> │                     │
   (angles)      └─────────────────────┘
                          │
                          ▼
                   5 servomoteurs
                  (bras physique)
```

- **Mode manuel (par défaut)** : les joysticks et boutons pilotent les servos directement.
- **Mode webcam** : si `controle_webcam.py` envoie des angles, l'Arduino bascule automatiquement
  sur ce contrôle. S'il n'y a plus de message pendant 500 ms, il revient en mode manuel.
- **Vers le PC** : quoi qu'il arrive, l'Arduino renvoie en continu l'état complet
  (axes joystick + 5 angles + 2 boutons) — c'est ce que lit `vue_3d_bras.py` pour afficher le bras en 3D.

⚠️ **Important** : un seul programme PC peut ouvrir le port série à la fois.
Tu ne peux donc pas lancer `controle_webcam.py` ET `vue_3d_bras.py` en même temps
sur le même port, sauf si tu utilises un outil de partage de port série (non inclus ici).
Lance l'un OU l'autre selon ce que tu veux faire à un instant donné.

## 🚀 Installation

### 1. Arduino
Ouvre `arduino/controle_5_servos/controle_5_servos.ino` dans l'IDE Arduino, sélectionne ta carte
et le bon port, puis upload.

### 2. Python
Crée un environnement virtuel avec une version de Python compatible avec MediaPipe (3.9 à 3.12) :

```powershell
cd Robot\python
py -3.12 -m venv venv
venv\Scripts\activate
pip install -r requirements.txt
```

## ▶️ Utilisation

**Pour piloter le bras avec la webcam :**
```powershell
py controle_webcam.py
```
(Modifie `PORT_SERIE = "COM5"` en haut du fichier selon ton port réel.)

**Pour afficher le bras en 3D (à partir des joysticks ou de la webcam) :**
```powershell
py vue_3d_bras.py
```
(Modifie `PORT = "COM3"` en haut du fichier selon ton port réel.)

## 🔧 Réglages à ajuster selon ton matériel

- `VITESSE_MAX`, `VITESSE_BOUTON` (.ino) : vitesse de déplacement manuel des servos.
- `LISSAGE_WEBCAM` (.ino) : fluidité du suivi webcam (plus bas = plus doux).
- `LONGUEUR_EPAULE`, `LONGUEUR_COUDE`, `LONGUEUR_POIGNET` (vue_3d_bras.py) : proportions réelles de ton bras.
- `calculer_angles_bras()` (controle_webcam.py) : mapping mouvement humain -> angle servo.
