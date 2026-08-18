"""
Script de contrôle des servomoteurs par webcam.

Utilise la nouvelle API MediaPipe Tasks (PoseLandmarker) pour détecter les
articulations du bras (épaule, coude, poignet) et calcule des angles à partir
de leurs positions. Ces angles sont envoyés à l'Arduino via le port série, au
format attendu par le sketch :

    "angle0,angle1,angle2,angle3,angle4\n"

Le sketch Arduino reproduit alors ces angles sur les 5 servos. Si ce script
s'arrête ou perd le bras de vue trop longtemps, l'Arduino repasse
automatiquement en contrôle manuel (joysticks + boutons) après 500 ms.

Installation requise :
    pip install opencv-python mediapipe pyserial

Note : ce script télécharge automatiquement le modèle de détection de pose
(~6 Mo) au premier lancement, dans le même dossier que le script.
"""

import math
import os
import time
import urllib.request

import cv2
import mediapipe as mp
import serial
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision

# ---------- CONFIGURATION ----------
PORT_SERIE = "COM4"        # Sur Windows : "COM3", "COM5", etc. Sur Linux/Mac : "/dev/ttyACM0" ou "/dev/ttyUSB0"
VITESSE_SERIE = 9600        # Doit correspondre à Serial.begin(9600) dans le sketch Arduino
INDEX_CAMERA = 0            # 0 = webcam par défaut. Change si tu as plusieurs caméras.
INTERVALLE_ENVOI = 0.05     # secondes entre deux envois (20 fois par seconde, largement assez)

DOSSIER_SCRIPT = os.path.dirname(os.path.abspath(__file__))
CHEMIN_MODELE = os.path.join(DOSSIER_SCRIPT, "pose_landmarker_lite.task")
URL_MODELE = (
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
    "pose_landmarker_lite/float16/1/pose_landmarker_lite.task"
)

# Indices des points clés du bras droit dans le modèle Pose de MediaPipe (33 points au total)
IDX_EPAULE_DROITE = 12
IDX_COUDE_DROIT = 14
IDX_POIGNET_DROIT = 16
IDX_HANCHE_DROITE = 24
IDX_INDEX_DROIT = 20

# Connexions à dessiner pour visualiser le bras détecté (paires d'indices)
CONNEXIONS_BRAS = [
    (IDX_HANCHE_DROITE, IDX_EPAULE_DROITE),
    (IDX_EPAULE_DROITE, IDX_COUDE_DROIT),
    (IDX_COUDE_DROIT, IDX_POIGNET_DROIT),
    (IDX_POIGNET_DROIT, IDX_INDEX_DROIT),
]


def telecharger_modele_si_absent():
    if os.path.exists(CHEMIN_MODELE):
        return
    print("Téléchargement du modèle de détection de pose (premier lancement)...")
    urllib.request.urlretrieve(URL_MODELE, CHEMIN_MODELE)
    print("Modèle téléchargé.")


def angle_entre_trois_points(a, b, c):
    """Calcule l'angle (en degrés) au point b, formé par les segments a-b et b-c."""
    ang_a = math.atan2(a[1] - b[1], a[0] - b[0])
    ang_c = math.atan2(c[1] - b[1], c[0] - b[0])
    angle = math.degrees(ang_a - ang_c)
    angle = abs(angle)
    if angle > 180:
        angle = 360 - angle
    return angle


def position_2d(landmark, largeur, hauteur):
    return (landmark.x * largeur, landmark.y * hauteur)


def calculer_angles_bras(landmarks, largeur, hauteur):
    """
    Calcule 5 angles à partir des points clés du bras droit détecté :
    - angle0 : épaule (élévation du bras par rapport au buste)
    - angle1 : coude (flexion du coude)
    - angle2 : poignet (orientation approximative, via l'index)
    - angle3 : rotation de l'épaule (ouverture latérale, basée sur la profondeur z)
    - angle4 : laissé à 90° par défaut (à adapter si tu pilotes une pince)

    Adapte cette fonction selon les articulations que tu veux vraiment piloter :
    c'est ici que se fait tout le mapping "mouvement humain -> angle servo".
    """
    epaule = position_2d(landmarks[IDX_EPAULE_DROITE], largeur, hauteur)
    coude = position_2d(landmarks[IDX_COUDE_DROIT], largeur, hauteur)
    poignet = position_2d(landmarks[IDX_POIGNET_DROIT], largeur, hauteur)
    hanche = position_2d(landmarks[IDX_HANCHE_DROITE], largeur, hauteur)
    index_doigt = position_2d(landmarks[IDX_INDEX_DROIT], largeur, hauteur)

    # Angle 0 : élévation de l'épaule (entre la hanche, l'épaule, et le coude)
    angle0 = angle_entre_trois_points(hanche, epaule, coude)

    # Angle 1 : flexion du coude (entre l'épaule, le coude, et le poignet)
    angle1 = angle_entre_trois_points(epaule, coude, poignet)

    # Angle 2 : orientation du poignet (entre le coude, le poignet, et l'index)
    angle2 = angle_entre_trois_points(coude, poignet, index_doigt)

    # Angle 3 : rotation latérale de l'épaule, approximée via la profondeur z
    diff_z = landmarks[IDX_COUDE_DROIT].z - landmarks[IDX_EPAULE_DROITE].z
    angle3 = max(0, min(180, 90 + diff_z * 300))

    # Angle 4 : laissé à 90° (à adapter si tu veux piloter une pince via les doigts)
    angle4 = 90

    return [
        int(max(0, min(180, angle0))),
        int(max(0, min(180, angle1))),
        int(max(0, min(180, angle2))),
        int(max(0, min(180, angle3))),
        int(max(0, min(180, angle4))),
    ]


def dessiner_bras(image, landmarks, largeur, hauteur):
    """Dessine les points et segments du bras détecté, sans dépendre de mp.solutions."""
    for depart, arrivee in CONNEXIONS_BRAS:
        p1 = position_2d(landmarks[depart], largeur, hauteur)
        p2 = position_2d(landmarks[arrivee], largeur, hauteur)
        cv2.line(image, (int(p1[0]), int(p1[1])), (int(p2[0]), int(p2[1])), (0, 255, 0), 3)

    for idx in [IDX_EPAULE_DROITE, IDX_COUDE_DROIT, IDX_POIGNET_DROIT, IDX_HANCHE_DROITE, IDX_INDEX_DROIT]:
        p = position_2d(landmarks[idx], largeur, hauteur)
        cv2.circle(image, (int(p[0]), int(p[1])), 6, (0, 0, 255), -1)


def main():
    telecharger_modele_si_absent()

    print(f"Connexion au port série {PORT_SERIE}...")
    arduino = serial.Serial(PORT_SERIE, VITESSE_SERIE, timeout=1, write_timeout=1)
    time.sleep(2)  # laisse le temps à l'Arduino de redémarrer après l'ouverture du port
    print("Connecté. Démarrage de la webcam...")

    base_options = mp_python.BaseOptions(model_asset_path=CHEMIN_MODELE)
    options = mp_vision.PoseLandmarkerOptions(
        base_options=base_options,
        running_mode=mp_vision.RunningMode.VIDEO,
        output_segmentation_masks=False,
        min_pose_detection_confidence=0.6,
        min_tracking_confidence=0.6,
    )
    landmarker = mp_vision.PoseLandmarker.create_from_options(options)

    cap = cv2.VideoCapture(INDEX_CAMERA)
    if not cap.isOpened():
        raise RuntimeError("Impossible d'ouvrir la webcam. Vérifie INDEX_CAMERA.")

    dernier_envoi = 0.0
    horodatage_ms = 0
    fps_estime = cap.get(cv2.CAP_PROP_FPS) or 30
    increment_ms = int(1000 / fps_estime)

    while True:
        ok, image = cap.read()
        if not ok:
            print("Image webcam non reçue, on continue...")
            continue

        image = cv2.flip(image, 1)  # effet miroir, plus intuitif pour l'utilisateur
        hauteur, largeur, _ = image.shape

        image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=image_rgb)

        horodatage_ms += increment_ms
        resultat = landmarker.detect_for_video(mp_image, horodatage_ms)

        if resultat.pose_landmarks:
            landmarks = resultat.pose_landmarks[0]  # première personne détectée
            angles = calculer_angles_bras(landmarks, largeur, hauteur)

            maintenant = time.time()
            if maintenant - dernier_envoi >= INTERVALLE_ENVOI:
                ligne = ",".join(str(a) for a in angles) + "\n"
                try:
                    arduino.write(ligne.encode("utf-8"))
                except serial.SerialTimeoutException:
                    print("⚠️  Timeout d'écriture série : l'Arduino ne répond pas assez vite, trame ignorée.")
                except serial.SerialException as e:
                    print(f"⚠️  Erreur série : {e}")
                dernier_envoi = maintenant

            dessiner_bras(image, landmarks, largeur, hauteur)

            texte = " | ".join(f"S{i}:{a}" for i, a in enumerate(angles))
            cv2.putText(
                image, texte, (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2,
            )

        cv2.imshow("Suivi du bras - Appuie sur 'q' pour quitter", image)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    landmarker.close()
    arduino.close()


if __name__ == "__main__":
    main()
