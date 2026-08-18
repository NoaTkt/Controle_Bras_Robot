"""
Contrôle des 5 servomoteurs par gestes de la main, définis par toi-même.

Principe :
    - Chaque combinaison "doigts levés / baissés" est un geste distinct.
    - Tu assignes un geste à chaque servo en l'enregistrant (touches 0 à 4 + ESPACE).
    - Quand tu refais ce geste devant la caméra, le servo correspondant devient actif
      et suit la hauteur de ta main (monter/descendre la main fait varier l'angle,
      par rapport à la hauteur où tu as enregistré le geste).
    - Si aucun geste enregistré n'est reconnu, TOUS les servos restent figés à leur
      dernière position (chaque moteur est donc bien contrôlé indépendamment).
    - Les gestes enregistrés sont sauvegardés dans gestes.json (persistant entre les
      lancements).

Contrôles :
    0, 1, 2, 3, 4   -> sélectionne le servo à (re)programmer
    ESPACE          -> enregistre le geste actuel de ta main pour le servo sélectionné
    Suppr / Retour  -> efface le geste enregistré pour le servo sélectionné
    q               -> quitte

Installation requise :
    pip install opencv-python mediapipe pyserial

Note : ce script télécharge automatiquement le modèle de détection de main
(~8 Mo) au premier lancement, dans le même dossier que le script.
"""

import json
import os
import time
import urllib.request

import cv2
import mediapipe as mp
import serial
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision

# ---------------- CONFIGURATION ----------------
PORT_SERIE = "COM4"         # Change selon ton port réel
VITESSE_SERIE = 115200
INDEX_CAMERA = 0
INTERVALLE_ENVOI = 0.05      # secondes entre deux envois série

DOSSIER_SCRIPT = os.path.dirname(os.path.abspath(__file__))
CHEMIN_MODELE = os.path.join(DOSSIER_SCRIPT, "hand_landmarker.task")
CHEMIN_GESTES = os.path.join(DOSSIER_SCRIPT, "gestes.json")
URL_MODELE = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/1/hand_landmarker.task"
)

NB_SERVOS = 5
NOMS_SERVOS = ["Base", "Epaule", "Coude", "Poignet", "Pince"]

# Sensibilité : combien de degrés par pixel de déplacement vertical de la main
# (par rapport à la résolution de la webcam, généralement 480-720px de haut)
SENSIBILITE_HAUTEUR = 0.5

# Indices des landmarks MediaPipe Hands utiles pour savoir si un doigt est levé
# (bout du doigt, puis articulation de référence plus bas dans la main)
DOIGTS = {
    "pouce": (4, 2),
    "index": (8, 5),
    "majeur": (12, 9),
    "annulaire": (16, 13),
    "auriculaire": (20, 17),
}
IDX_POIGNET = 0


def telecharger_modele_si_absent():
    if os.path.exists(CHEMIN_MODELE):
        return
    print("Téléchargement du modèle de détection de main (premier lancement)...")
    urllib.request.urlretrieve(URL_MODELE, CHEMIN_MODELE)
    print("Modèle téléchargé.")


def distance(a, b):
    return ((a.x - b.x) ** 2 + (a.y - b.y) ** 2) ** 0.5


def calculer_doigts_leves(landmarks):
    """
    Renvoie un tuple de 5 booléens (pouce, index, majeur, annulaire, auriculaire),
    True si le doigt est étendu, False s'il est replié.

    Méthode indépendante de l'orientation de la main : un doigt est considéré
    "levé" si son extrémité est nettement plus loin du poignet que son articulation
    de référence (donc qu'il soit tendu vers le haut, le bas, ou le côté, peu importe).
    """
    poignet = landmarks[IDX_POIGNET]
    resultat = []
    for nom, (idx_bout, idx_ref) in DOIGTS.items():
        dist_bout = distance(landmarks[idx_bout], poignet)
        dist_ref = distance(landmarks[idx_ref], poignet)
        resultat.append(dist_bout > dist_ref * 1.15)
    return tuple(resultat)


def hauteur_main(landmarks, hauteur_image):
    """Hauteur (en pixels image) du centre approximatif de la paume (poignet)."""
    return landmarks[IDX_POIGNET].y * hauteur_image


def charger_gestes():
    """Charge les gestes sauvegardés depuis le disque, s'ils existent."""
    if os.path.exists(CHEMIN_GESTES):
        with open(CHEMIN_GESTES, "r", encoding="utf-8") as f:
            donnees = json.load(f)
        # JSON ne stocke pas les tuples ni les clés entières -> on reconvertit
        return {int(k): tuple(v) for k, v in donnees.items()}
    return {}


def sauvegarder_gestes(gestes):
    with open(CHEMIN_GESTES, "w", encoding="utf-8") as f:
        json.dump({str(k): list(v) for k, v in gestes.items()}, f, indent=2)


def dessiner_main(image, landmarks, largeur, hauteur):
    connexions = [
        (0, 1), (1, 2), (2, 3), (3, 4),       # pouce
        (0, 5), (5, 6), (6, 7), (7, 8),       # index
        (0, 9), (9, 10), (10, 11), (11, 12),  # majeur
        (0, 13), (13, 14), (14, 15), (15, 16),  # annulaire
        (0, 17), (17, 18), (18, 19), (19, 20),  # auriculaire
        (5, 9), (9, 13), (13, 17),            # paume
    ]
    for a, b in connexions:
        pa = (int(landmarks[a].x * largeur), int(landmarks[a].y * hauteur))
        pb = (int(landmarks[b].x * largeur), int(landmarks[b].y * hauteur))
        cv2.line(image, pa, pb, (0, 200, 0), 2)
    for lm in landmarks:
        p = (int(lm.x * largeur), int(lm.y * hauteur))
        cv2.circle(image, p, 4, (0, 0, 255), -1)


def touche_fleche_gauche(code):
    return code in (2424832, 65361, 81)  # Windows, Linux (X11), variante


def touche_fleche_droite(code):
    return code in (2555904, 65363, 83)  # Windows, Linux (X11), variante


def vider_buffer_entrant(arduino):
    """Vide en continu ce que l'Arduino renvoie (état pour la vue 3D), pour ne jamais le bloquer."""
    try:
        if arduino.in_waiting > 0:
            arduino.read(arduino.in_waiting)
    except serial.SerialException:
        pass


def main():
    telecharger_modele_si_absent()

    print(f"Connexion au port série {PORT_SERIE}...")
    arduino = serial.Serial(PORT_SERIE, VITESSE_SERIE, timeout=1, write_timeout=1)
    time.sleep(2)
    print("Connecté. Démarrage de la webcam...")

    base_options = mp_python.BaseOptions(model_asset_path=CHEMIN_MODELE)
    options = mp_vision.HandLandmarkerOptions(
        base_options=base_options,
        running_mode=mp_vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_tracking_confidence=0.6,
    )
    detecteur = mp_vision.HandLandmarker.create_from_options(options)

    cap = cv2.VideoCapture(INDEX_CAMERA)
    if not cap.isOpened():
        raise RuntimeError("Impossible d'ouvrir la webcam. Vérifie INDEX_CAMERA.")

    fps_estime = cap.get(cv2.CAP_PROP_FPS) or 30
    increment_ms = int(1000 / fps_estime)
    horodatage_ms = 0

    # gestes[index_servo] = tuple de 5 booléens (le geste assigné à ce servo)
    gestes = charger_gestes()
    # hauteur_reference[index_servo] = hauteur de la main au moment de l'enregistrement du geste
    hauteur_reference = {}

    angles_servos = [90] * NB_SERVOS  # angle actuel de chaque servo (figé tant qu'inactif)
    servo_selectionne = 0
    dernier_envoi = 0.0

    print("\n=== Gestes déjà enregistrés ===")
    for i, nom in enumerate(NOMS_SERVOS):
        etat_geste = gestes.get(i, "aucun")
        print(f"  Servo {i} ({nom}) : {etat_geste}")
    print(
        "\nTouches : Flèches gauche/droite = sélectionner un servo | ESPACE = enregistrer le geste actuel\n"
        "          Suppr = effacer le geste du servo sélectionné | q = quitter\n"
    )

    servo_actif_precedent = None
    angle_reference = {}  # angle_reference[servo] = angle du servo au moment où son geste a démarré

    while True:
        vider_buffer_entrant(arduino)

        ok, image = cap.read()
        if not ok:
            continue

        image = cv2.flip(image, 1)
        hauteur_img, largeur_img, _ = image.shape

        image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=image_rgb)
        horodatage_ms += increment_ms
        resultat = detecteur.detect_for_video(mp_image, horodatage_ms)

        touche = cv2.waitKeyEx(1)

        # ---- Sélection du servo à programmer (flèches gauche/droite) ----
        if touche_fleche_gauche(touche):
            servo_selectionne = (servo_selectionne - 1) % NB_SERVOS
            print(f"-> Servo sélectionné : {servo_selectionne} ({NOMS_SERVOS[servo_selectionne]})")
        elif touche_fleche_droite(touche):
            servo_selectionne = (servo_selectionne + 1) % NB_SERVOS
            print(f"-> Servo sélectionné : {servo_selectionne} ({NOMS_SERVOS[servo_selectionne]})")

        geste_actuel = None
        servo_actif = None

        if resultat.hand_landmarks:
            landmarks = resultat.hand_landmarks[0]
            dessiner_main(image, landmarks, largeur_img, hauteur_img)
            geste_actuel = calculer_doigts_leves(landmarks)
            hauteur_actuelle = hauteur_main(landmarks, hauteur_img)

            # ---- Enregistrement du geste (ESPACE) ----
            if touche == 32:  # ESPACE
                gestes[servo_selectionne] = geste_actuel
                sauvegarder_gestes(gestes)
                print(
                    f"✅ Geste enregistré pour le servo {servo_selectionne} "
                    f"({NOMS_SERVOS[servo_selectionne]}) : {geste_actuel}"
                )

            # ---- Recherche d'un servo dont le geste correspond exactement ----
            correspondances = [idx for idx, g in gestes.items() if g == geste_actuel]
            if len(correspondances) == 1:
                servo_actif = correspondances[0]

                # Nouvelle activation de ce geste : on fige la référence à l'INSTANT PRÉSENT,
                # en partant de l'angle ACTUEL du servo (pas d'une valeur fixe comme 90°).
                if servo_actif != servo_actif_precedent:
                    hauteur_reference[servo_actif] = hauteur_actuelle
                    angle_reference[servo_actif] = angles_servos[servo_actif]

                ecart_px = hauteur_reference[servo_actif] - hauteur_actuelle  # main qui monte -> écart positif
                angle = angle_reference[servo_actif] + ecart_px * SENSIBILITE_HAUTEUR
                angles_servos[servo_actif] = int(max(0, min(180, angle)))
            elif len(correspondances) > 1:
                cv2.putText(
                    image, "Geste ambigu (assigné à plusieurs servos)", (10, hauteur_img - 45),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 140, 255), 2,
                )

        servo_actif_precedent = servo_actif  # mémorise pour détecter la PROCHAINE nouvelle activation

        # ---- Effacer le geste du servo sélectionné (touche Suppr / Retour arrière) ----
        if touche in (8, 127):  # Backspace ou Delete selon le système
            if servo_selectionne in gestes:
                del gestes[servo_selectionne]
                hauteur_reference.pop(servo_selectionne, None)
                sauvegarder_gestes(gestes)
                print(f"🗑️  Geste effacé pour le servo {servo_selectionne}.")

        # ---- Envoi série (les servos sans geste actif restent figés à leur valeur courante) ----
        maintenant = time.time()
        if maintenant - dernier_envoi >= INTERVALLE_ENVOI:
            ligne = ",".join(str(a) for a in angles_servos) + "\n"
            try:
                arduino.write(ligne.encode("utf-8"))
            except serial.SerialTimeoutException:
                print("⚠️  Timeout d'écriture série, trame ignorée.")
            except serial.SerialException as e:
                print(f"⚠️  Erreur série : {e}")
            dernier_envoi = maintenant

        # ---- Overlay d'information ----
        y = 30
        cv2.putText(
            image, f"Servo selectionne : {servo_selectionne} ({NOMS_SERVOS[servo_selectionne]})",
            (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2,
        )
        y += 28
        if geste_actuel is not None:
            cv2.putText(
                image, f"Geste actuel : {geste_actuel}",
                (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 2,
            )
            y += 26
        if servo_actif is not None:
            cv2.putText(
                image, f"ACTIF -> Servo {servo_actif} ({NOMS_SERVOS[servo_actif]}) : {angles_servos[servo_actif]}°",
                (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2,
            )
        y += 30
        texte_angles = " | ".join(f"{n[:4]}:{a}" for n, a in zip(NOMS_SERVOS, angles_servos))
        cv2.putText(
            image, texte_angles, (10, hauteur_img - 15),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
        )

        cv2.imshow("Controle par gestes - 0-4: selection | ESPACE: enregistrer | q: quitter", image)
        if touche == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    detecteur.close()
    arduino.close()


if __name__ == "__main__":
    main()
