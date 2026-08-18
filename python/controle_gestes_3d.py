"""
Vue 3D du bras + contrôle par gestes de la main, dans une seule fenêtre.

ARCHITECTURE (important pour les performances) :
    - Un THREAD D'ARRIÈRE-PLAN s'occupe uniquement de la webcam + détection MediaPipe
      (la partie la plus lente). Il met à jour des variables partagées (geste détecté,
      image d'aperçu) protégées par un verrou (Lock).
    - Le THREAD PRINCIPAL s'occupe du rendu 3D, de la lecture/écriture série, et de
      l'affichage. Il lit simplement les dernières valeurs calculées par le thread
      d'arrière-plan, sans jamais l'attendre.
    Résultat : même si la détection de main est lente (webcam capricieuse, CPU chargé),
    la vue 3D et la communication avec l'Arduino restent fluides.

Mapping des servos :
    servo[0] (pin 2) -> rotation de la base
    servo[1] (pin 3) -> épaule
    servo[2] (pin 4) -> coude
    servo[3] (pin 5) -> poignet
    servo[4] (pin 6) -> pince

Contrôles :
    - Clic gauche + glisser sur la vue 3D : tourne la caméra
    - Molette : zoom / dézoom
    - Flèches gauche/droite : sélectionne le servo à programmer
    - ESPACE (maintenue) : enregistre le geste actuel de la main pour le servo sélectionné
    - Suppr / Retour arrière : efface le geste du servo sélectionné
    - Clic sur le bouton en haut à droite (ou touche M) : verrouille Auto/Manuel/Webcam
    - Échap ou fermeture de la fenêtre : quitte

Installation requise :
    pip install pygame PyOpenGL PyOpenGL_accelerate pyserial opencv-python mediapipe
"""

import json
import math
import os
import threading
import time
import urllib.request

import cv2
import mediapipe as mp
import pygame
import serial
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision
from OpenGL.GL import *
from OpenGL.GLU import *

# ---------------- CONFIGURATION GÉNÉRALE ----------------
PORT = "COM4"   # Change selon ton port réel
BAUD = 115200

LARGEUR, HAUTEUR = 1280, 800
INDEX_CAMERA = 0
INTERVALLE_ENVOI = 0.05  # secondes entre deux envois série

LARGEUR_CAPTURE, HAUTEUR_CAPTURE = 640, 480
LARGEUR_APERCU, HAUTEUR_APERCU = 360, 270

DOSSIER_SCRIPT = os.path.dirname(os.path.abspath(__file__))
CHEMIN_MODELE = os.path.join(DOSSIER_SCRIPT, "hand_landmarker.task")
CHEMIN_GESTES = os.path.join(DOSSIER_SCRIPT, "gestes.json")
URL_MODELE = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/1/hand_landmarker.task"
)

NB_SERVOS = 5
NOMS_SERVOS = ["Base", "Epaule", "Coude", "Poignet", "Pince"]
SENSIBILITE_HAUTEUR = 0.5

DOIGTS = {
    "pouce": (4, 2),
    "index": (8, 5),
    "majeur": (12, 9),
    "annulaire": (16, 13),
    "auriculaire": (20, 17),
}
IDX_POIGNET = 0

# ---------------- GÉOMÉTRIE & COULEURS DU BRAS 3D ----------------
LONGUEUR_BASE = 1.0
LONGUEUR_EPAULE = 2.5
LONGUEUR_COUDE = 2.2
LONGUEUR_POIGNET = 1.0
OUVERTURE_PINCE_MAX = 0.8

COULEUR_FOND = (0.06, 0.07, 0.10)
COULEUR_SOCLE = (0.45, 0.47, 0.52)
COULEUR_EPAULE = (0.75, 0.30, 0.28)
COULEUR_COUDE = (0.27, 0.55, 0.78)
COULEUR_POIGNET = (0.36, 0.70, 0.46)
COULEUR_PINCE = (0.92, 0.68, 0.20)
COULEUR_ARTICULATION = (0.85, 0.85, 0.88)


# ============================================================================
# ÉTAT DU BRAS (mis à jour par la lecture série, lu par le rendu 3D)
# ============================================================================
class EtatBras:
    def __init__(self):
        self.angle_base = 90.0
        self.angle_epaule = 90.0
        self.angle_coude = 90.0
        self.angle_poignet = 90.0
        self.angle_pince = 90.0
        self.bouton1 = 0
        self.bouton2 = 0
        self.connecte = False
        self.mode_reel = 0
        self.avertissement_format_affiche = False


etat = EtatBras()

mode_force_actuel = "AUTO"
LIBELLES_MODE_FORCE = {"AUTO": "Auto", "MANUEL": "Forcer Manuel", "WEBCAM": "Forcer Webcam"}
COMMANDES_MODE_FORCE = {"AUTO": "A", "MANUEL": "M", "WEBCAM": "W"}


# ============================================================================
# SÉRIE (utilisée uniquement par le thread principal)
# ============================================================================
def ouvrir_port_serie():
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0, write_timeout=0.5)
        time.sleep(1.5)
        return ser
    except serial.SerialException:
        return None


def lire_serie(ser):
    if ser is None:
        return ser

    # ---- Étape 1 : lecture brute du port. Seules les VRAIES erreurs de connexion
    # (port débranché, etc.) doivent faire perdre la connexion. ----
    try:
        if ser.in_waiting == 0:
            return ser
        ligne_brute = ser.readline()
    except (serial.SerialException, OSError) as e:
        print(f"⚠️  Connexion série perdue : {e}")
        etat.connecte = False
        try:
            ser.close()
        except Exception:
            pass
        return None

    # ---- Étape 2 : parsing de la ligne. Une ligne corrompue/tronquée (ce qui arrive
    # de temps en temps en lecture non bloquante) est simplement ignorée, SANS jamais
    # fermer la connexion -- rouvrir le port réinitialiserait l'Arduino pour rien. ----
    try:
        ligne = ligne_brute.decode(errors="ignore").strip()
        if not ligne:
            return ser
        parts = ligne.split(",")
        if len(parts) >= 12:
            valeurs = list(map(int, parts))
            etat.angle_base = valeurs[4]
            etat.angle_epaule = valeurs[5]
            etat.angle_coude = valeurs[6]
            etat.angle_poignet = valeurs[7]
            etat.angle_pince = valeurs[8]
            etat.bouton1 = valeurs[9]
            etat.bouton2 = valeurs[10]
            etat.mode_reel = valeurs[11]
            etat.connecte = True
        elif not etat.avertissement_format_affiche:
            print(f"⚠️  Ligne série inattendue, ignorée : {ligne!r}")
            etat.avertissement_format_affiche = True
    except (ValueError, UnicodeDecodeError):
        pass  # ligne mal formée : on l'ignore simplement, la connexion reste active

    return ser


def envoyer_angles(ser, angles):
    if ser is None:
        return
    try:
        ligne = ",".join(str(int(a)) for a in angles) + "\n"
        ser.write(ligne.encode("utf-8"))
    except serial.SerialTimeoutException:
        pass  # on ignore simplement cette trame, pas grave si une commande sur 20 est perdue
    except serial.SerialException as e:
        print(f"⚠️  Erreur série : {e}")


def cycler_mode_force(ser):
    global mode_force_actuel
    ordre = ["AUTO", "MANUEL", "WEBCAM"]
    mode_force_actuel = ordre[(ordre.index(mode_force_actuel) + 1) % len(ordre)]
    if ser is not None:
        try:
            ser.write((COMMANDES_MODE_FORCE[mode_force_actuel] + "\n").encode("utf-8"))
        except serial.SerialException:
            pass


# ============================================================================
# GESTES (fonctions pures, utilisées par le thread caméra)
# ============================================================================
def telecharger_modele_si_absent():
    if os.path.exists(CHEMIN_MODELE):
        return
    print("Téléchargement du modèle de détection de main (premier lancement)...")
    urllib.request.urlretrieve(URL_MODELE, CHEMIN_MODELE)
    print("Modèle téléchargé.")


def distance(a, b):
    return ((a.x - b.x) ** 2 + (a.y - b.y) ** 2) ** 0.5


def calculer_doigts_leves(landmarks):
    poignet = landmarks[IDX_POIGNET]
    resultat = []
    for nom, (idx_bout, idx_ref) in DOIGTS.items():
        dist_bout = distance(landmarks[idx_bout], poignet)
        dist_ref = distance(landmarks[idx_ref], poignet)
        resultat.append(dist_bout > dist_ref * 1.15)
    return tuple(resultat)


def hauteur_main(landmarks, hauteur_image):
    return landmarks[IDX_POIGNET].y * hauteur_image


def charger_gestes():
    if os.path.exists(CHEMIN_GESTES):
        with open(CHEMIN_GESTES, "r", encoding="utf-8") as f:
            donnees = json.load(f)
        return {int(k): tuple(v) for k, v in donnees.items()}
    return {}


def sauvegarder_gestes(gestes):
    with open(CHEMIN_GESTES, "w", encoding="utf-8") as f:
        json.dump({str(k): list(v) for k, v in gestes.items()}, f, indent=2)


def dessiner_main_sur_image(image, landmarks, largeur, hauteur):
    connexions = [
        (0, 1), (1, 2), (2, 3), (3, 4),
        (0, 5), (5, 6), (6, 7), (7, 8),
        (0, 9), (9, 10), (10, 11), (11, 12),
        (0, 13), (13, 14), (14, 15), (15, 16),
        (0, 17), (17, 18), (18, 19), (19, 20),
        (5, 9), (9, 13), (13, 17),
    ]
    for a, b in connexions:
        pa = (int(landmarks[a].x * largeur), int(landmarks[a].y * hauteur))
        pb = (int(landmarks[b].x * largeur), int(landmarks[b].y * hauteur))
        cv2.line(image, pa, pb, (0, 200, 0), 2)
    for lm in landmarks:
        p = (int(lm.x * largeur), int(lm.y * hauteur))
        cv2.circle(image, p, 4, (0, 0, 255), -1)


def calculer_rectangle_letterbox(largeur_source, hauteur_source, largeur_boite, hauteur_boite):
    ratio = min(largeur_boite / largeur_source, hauteur_boite / hauteur_source)
    return int(largeur_source * ratio), int(hauteur_source * ratio)


def preparer_image_apercu(image_bgr):
    """Redimensionne SANS déformer (letterbox) et centre sur un fond noir de taille fixe."""
    hauteur_src, largeur_src = image_bgr.shape[:2]
    largeur_finale, hauteur_finale = calculer_rectangle_letterbox(
        largeur_src, hauteur_src, LARGEUR_APERCU, HAUTEUR_APERCU
    )
    image_redim = cv2.resize(image_bgr, (largeur_finale, hauteur_finale))
    return cv2.copyMakeBorder(
        image_redim,
        top=(HAUTEUR_APERCU - hauteur_finale) // 2,
        bottom=HAUTEUR_APERCU - hauteur_finale - (HAUTEUR_APERCU - hauteur_finale) // 2,
        left=(LARGEUR_APERCU - largeur_finale) // 2,
        right=LARGEUR_APERCU - largeur_finale - (LARGEUR_APERCU - largeur_finale) // 2,
        borderType=cv2.BORDER_CONSTANT,
        value=(0, 0, 0),
    )


# ============================================================================
# THREAD CAMÉRA + GESTES (tourne en arrière-plan, indépendamment du rendu)
# ============================================================================
class ThreadCamera(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.verrou = threading.Lock()

        # ---- Variables partagées (accès protégé par self.verrou) ----
        self.image_apercu_rgb = None      # dernière image (letterbox, RGB) pour l'aperçu
        self.geste_actuel = None          # tuple de 5 booléens, ou None si pas de main
        self.servo_actif = None           # index du servo actuellement piloté par un geste
        self.angles_cibles = [90] * NB_SERVOS
        self.gestes = charger_gestes()
        self.servo_selectionne = 0
        self.demande_enregistrement = False  # mis à True par le thread principal (touche ESPACE)
        self.demande_effacement = False      # idem pour Suppr

        self._hauteur_reference = {}
        self._angle_reference = {}
        self._servo_actif_precedent = None

        self._arret_demande = False

    def arreter(self):
        self._arret_demande = True

    def selectionner_servo(self, delta):
        with self.verrou:
            self.servo_selectionne = (self.servo_selectionne + delta) % NB_SERVOS

    def demander_enregistrement_geste(self):
        with self.verrou:
            self.demande_enregistrement = True

    def demander_effacement_geste(self):
        with self.verrou:
            self.demande_effacement = True

    def run(self):
        telecharger_modele_si_absent()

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
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, LARGEUR_CAPTURE)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HAUTEUR_CAPTURE)
        if not cap.isOpened():
            print("⚠️  Impossible d'ouvrir la webcam. Le contrôle par gestes sera désactivé.")
            return

        fps_estime = cap.get(cv2.CAP_PROP_FPS) or 30
        increment_ms = int(1000 / fps_estime)
        horodatage_ms = 0

        print("\n=== Gestes déjà enregistrés ===")
        for i, nom in enumerate(NOMS_SERVOS):
            print(f"  Servo {i} ({nom}) : {self.gestes.get(i, 'aucun')}")

        while not self._arret_demande:
            ok, image = cap.read()
            if not ok:
                time.sleep(0.05)
                continue

            image = cv2.flip(image, 1)
            hauteur_img, largeur_img, _ = image.shape

            image_rgb_mp = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=image_rgb_mp)
            horodatage_ms += increment_ms
            resultat = detecteur.detect_for_video(mp_image, horodatage_ms)

            geste_actuel = None
            servo_actif = None

            with self.verrou:
                enregistrer = self.demande_enregistrement
                self.demande_enregistrement = False
                effacer = self.demande_effacement
                self.demande_effacement = False
                servo_selectionne = self.servo_selectionne

            if resultat.hand_landmarks:
                landmarks = resultat.hand_landmarks[0]
                dessiner_main_sur_image(image, landmarks, largeur_img, hauteur_img)
                geste_actuel = calculer_doigts_leves(landmarks)
                hauteur_actuelle = hauteur_main(landmarks, hauteur_img)

                if enregistrer:
                    with self.verrou:
                        self.gestes[servo_selectionne] = geste_actuel
                        sauvegarder_gestes(self.gestes)
                    print(f"✅ Geste enregistré pour le servo {servo_selectionne} ({NOMS_SERVOS[servo_selectionne]})")

                with self.verrou:
                    correspondances = [idx for idx, g in self.gestes.items() if g == geste_actuel]
                    if len(correspondances) == 1:
                        servo_actif = correspondances[0]
                        if servo_actif != self._servo_actif_precedent:
                            self._hauteur_reference[servo_actif] = hauteur_actuelle
                            self._angle_reference[servo_actif] = self.angles_cibles[servo_actif]
                        ecart_px = self._hauteur_reference[servo_actif] - hauteur_actuelle
                        angle = self._angle_reference[servo_actif] + ecart_px * SENSIBILITE_HAUTEUR
                        self.angles_cibles[servo_actif] = int(max(0, min(180, angle)))

            if effacer:
                with self.verrou:
                    if servo_selectionne in self.gestes:
                        del self.gestes[servo_selectionne]
                        self._hauteur_reference.pop(servo_selectionne, None)
                        sauvegarder_gestes(self.gestes)
                        print(f"🗑️  Geste effacé pour le servo {servo_selectionne}.")

            self._servo_actif_precedent = servo_actif

            toile = preparer_image_apercu(image)
            toile_rgb = cv2.cvtColor(toile, cv2.COLOR_BGR2RGB)

            with self.verrou:
                self.image_apercu_rgb = toile_rgb
                self.geste_actuel = geste_actuel
                self.servo_actif = servo_actif

        cap.release()
        detecteur.close()


# ============================================================================
# RENDU 3D DU BRAS
# ============================================================================
def couleur(c, alpha=1.0):
    glColor4f(c[0], c[1], c[2], alpha)


_QUADRIC_PARTAGE = None


def quadric_partage():
    global _QUADRIC_PARTAGE
    if _QUADRIC_PARTAGE is None:
        _QUADRIC_PARTAGE = gluNewQuadric()
        gluQuadricNormals(_QUADRIC_PARTAGE, GLU_SMOOTH)
    return _QUADRIC_PARTAGE


def dessiner_cylindre(rayon, longueur, segments=20):
    quad = quadric_partage()
    gluCylinder(quad, rayon, rayon * 0.88, longueur, segments, 4)
    gluDisk(quad, 0, rayon, segments, 1)
    glPushMatrix()
    glTranslatef(0, 0, longueur)
    gluDisk(quad, 0, rayon * 0.88, segments, 1)
    glPopMatrix()


def dessiner_articulation(rayon=0.32):
    couleur(COULEUR_ARTICULATION)
    gluSphere(quadric_partage(), rayon, 14, 14)


def dessiner_pince(ouverture):
    ecart = ouverture * (OUVERTURE_PINCE_MAX / 2)
    couleur(COULEUR_PINCE)
    for signe in (-1, 1):
        glPushMatrix()
        glTranslatef(signe * ecart, 0, 0)
        glRotatef(signe * 15, 0, 1, 0)
        dessiner_cylindre(0.09, 0.8)
        glPopMatrix()


def dessiner_bras():
    couleur(COULEUR_SOCLE)
    glPushMatrix()
    dessiner_cylindre(0.65, LONGUEUR_BASE)

    glTranslatef(0, 0, LONGUEUR_BASE)
    dessiner_articulation(0.4)

    glRotatef(etat.angle_base - 90, 0, 0, 1)

    glRotatef(etat.angle_epaule - 90, 1, 0, 0)
    couleur(COULEUR_EPAULE)
    dessiner_cylindre(0.34, LONGUEUR_EPAULE)
    glTranslatef(0, 0, LONGUEUR_EPAULE)
    dessiner_articulation(0.3)

    glRotatef(etat.angle_coude - 90, 1, 0, 0)
    couleur(COULEUR_COUDE)
    dessiner_cylindre(0.27, LONGUEUR_COUDE)
    glTranslatef(0, 0, LONGUEUR_COUDE)
    dessiner_articulation(0.24)

    glRotatef(etat.angle_poignet - 90, 1, 0, 0)
    couleur(COULEUR_POIGNET)
    dessiner_cylindre(0.2, LONGUEUR_POIGNET)
    glTranslatef(0, 0, LONGUEUR_POIGNET)
    dessiner_articulation(0.18)

    dessiner_pince((etat.angle_pince - 90) / 90.0)

    glPopMatrix()


def dessiner_sol():
    glDisable(GL_LIGHTING)
    couleur((0.10, 0.11, 0.14))
    glBegin(GL_QUADS)
    taille = 10
    glVertex3f(-taille, -taille, 0)
    glVertex3f(taille, -taille, 0)
    glVertex3f(taille, taille, 0)
    glVertex3f(-taille, taille, 0)
    glEnd()

    couleur((0.16, 0.17, 0.21))
    glBegin(GL_LINES)
    for i in range(-taille, taille + 1):
        glVertex3f(i, -taille, 0.005)
        glVertex3f(i, taille, 0.005)
        glVertex3f(-taille, i, 0.005)
        glVertex3f(taille, i, 0.005)
    glEnd()
    glEnable(GL_LIGHTING)


def dessiner_axes():
    glDisable(GL_LIGHTING)
    glLineWidth(2.5)
    glBegin(GL_LINES)
    glColor3f(0.9, 0.2, 0.2); glVertex3f(0, 0, 0.02); glVertex3f(1.2, 0, 0.02)
    glColor3f(0.2, 0.9, 0.2); glVertex3f(0, 0, 0.02); glVertex3f(0, 1.2, 0.02)
    glColor3f(0.2, 0.5, 0.95); glVertex3f(0, 0, 0.02); glVertex3f(0, 0, 1.2)
    glEnd()
    glLineWidth(1.0)
    glEnable(GL_LIGHTING)


def configurer_lumiere():
    glEnable(GL_LIGHTING)
    glEnable(GL_LIGHT0)
    glLightfv(GL_LIGHT0, GL_POSITION, (6, -4, 12, 1))
    glLightfv(GL_LIGHT0, GL_DIFFUSE, (0.95, 0.95, 0.95, 1))
    glLightfv(GL_LIGHT0, GL_AMBIENT, (0.35, 0.35, 0.38, 1))
    glLightfv(GL_LIGHT0, GL_SPECULAR, (0.4, 0.4, 0.4, 1))
    glEnable(GL_LIGHT1)
    glLightfv(GL_LIGHT1, GL_POSITION, (-6, 4, 6, 1))
    glLightfv(GL_LIGHT1, GL_DIFFUSE, (0.25, 0.25, 0.3, 1))
    glEnable(GL_COLOR_MATERIAL)
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
    glEnable(GL_NORMALIZE)


# ============================================================================
# OVERLAYS 2D (textures persistantes : créées une fois, juste mises à jour ensuite)
# ============================================================================
_TEXTURES_PERSISTANTES = {}


def obtenir_texture_persistante(nom, largeur, hauteur):
    if nom not in _TEXTURES_PERSISTANTES or _TEXTURES_PERSISTANTES[nom][1:] != (largeur, hauteur):
        texture_id = glGenTextures(1)
        glBindTexture(GL_TEXTURE_2D, texture_id)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, largeur, hauteur, 0, GL_RGBA, GL_UNSIGNED_BYTE, None)
        _TEXTURES_PERSISTANTES[nom] = (texture_id, largeur, hauteur)
    return _TEXTURES_PERSISTANTES[nom]


def mettre_a_jour_texture_surface(nom, surface):
    largeur, hauteur = surface.get_size()
    texture_id, _, _ = obtenir_texture_persistante(nom, largeur, hauteur)
    donnees = pygame.image.tostring(surface, "RGBA", True)
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, largeur, hauteur, GL_RGBA, GL_UNSIGNED_BYTE, donnees)
    return texture_id


def mettre_a_jour_texture_image_rgb(nom, image_rgb):
    hauteur, largeur = image_rgb.shape[:2]
    texture_id, _, _ = obtenir_texture_persistante(nom, largeur, hauteur)
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, largeur, hauteur, GL_RGB, GL_UNSIGNED_BYTE, image_rgb.tobytes())
    return texture_id


def demarrer_overlay_2d():
    glMatrixMode(GL_PROJECTION)
    glPushMatrix()
    glLoadIdentity()
    glOrtho(0, LARGEUR, HAUTEUR, 0, -1, 1)
    glMatrixMode(GL_MODELVIEW)
    glPushMatrix()
    glLoadIdentity()
    glDisable(GL_LIGHTING)
    glDisable(GL_DEPTH_TEST)
    glEnable(GL_TEXTURE_2D)
    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)


def terminer_overlay_2d():
    glDisable(GL_TEXTURE_2D)
    glDisable(GL_BLEND)
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)
    glPopMatrix()
    glMatrixMode(GL_PROJECTION)
    glPopMatrix()
    glMatrixMode(GL_MODELVIEW)


def dessiner_quad_texture(texture_id, x, y, largeur, hauteur):
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glColor4f(1, 1, 1, 1)
    glBegin(GL_QUADS)
    glTexCoord2f(0, 1); glVertex2f(x, y)
    glTexCoord2f(1, 1); glVertex2f(x + largeur, y)
    glTexCoord2f(1, 0); glVertex2f(x + largeur, y + hauteur)
    glTexCoord2f(0, 0); glVertex2f(x, y + hauteur)
    glEnd()


def dessiner_hud(police, servo_selectionne, gestes, geste_actuel, servo_actif):
    lignes = [
        f"Mode actif : {'WEBCAM' if etat.mode_reel == 1 else 'MANUEL'}",
        f"Verrouillage : {LIBELLES_MODE_FORCE[mode_force_actuel]}",
        f"Connexion série : {'OK' if etat.connecte else 'absente'}",
        "",
        f"Servo selectionne : {servo_selectionne} ({NOMS_SERVOS[servo_selectionne]})",
        f"Geste assigne : {gestes.get(servo_selectionne, 'aucun')}",
        f"Geste detecte  : {geste_actuel if geste_actuel else '-'}",
        "",
        f"Base    (servo0) : {etat.angle_base:5.0f}°",
        f"Epaule  (servo1) : {etat.angle_epaule:5.0f}°",
        f"Coude   (servo2) : {etat.angle_coude:5.0f}°",
        f"Poignet (servo3) : {etat.angle_poignet:5.0f}°",
        f"Pince   (servo4) : {etat.angle_pince:5.0f}°",
        "",
        f"ACTIF -> {NOMS_SERVOS[servo_actif]}" if servo_actif is not None else "",
    ]

    largeur_panneau, hauteur_ligne = 460, 22
    hauteur_panneau = hauteur_ligne * len(lignes) + 16

    surface = pygame.Surface((largeur_panneau, hauteur_panneau), pygame.SRCALPHA)
    surface.fill((10, 12, 16, 185))

    y = 8
    for ligne in lignes:
        c = (235, 235, 240)
        if "WEBCAM" in ligne:
            c = (120, 220, 140)
        elif "MANUEL" in ligne and "Mode actif" in ligne:
            c = (240, 180, 80)
        elif "ACTIF ->" in ligne:
            c = (120, 220, 140)
        elif "Servo selectionne" in ligne:
            c = (255, 255, 0)
        if ligne:
            texte_rendu = police.render(ligne, True, c)
            surface.blit(texte_rendu, (10, y))
        y += hauteur_ligne

    texture_id = mettre_a_jour_texture_surface("hud", surface)
    demarrer_overlay_2d()
    dessiner_quad_texture(texture_id, 16, 16, largeur_panneau, hauteur_panneau)
    terminer_overlay_2d()


def dessiner_bouton_mode(police):
    largeur_bouton, hauteur_bouton = 220, 44
    x = LARGEUR - largeur_bouton - 16
    y = 16

    if mode_force_actuel == "MANUEL":
        couleur_fond = (200, 120, 30, 220)
    elif mode_force_actuel == "WEBCAM":
        couleur_fond = (40, 170, 90, 220)
    else:
        couleur_fond = (50, 55, 65, 220)

    surface = pygame.Surface((largeur_bouton, hauteur_bouton), pygame.SRCALPHA)
    surface.fill(couleur_fond)
    pygame.draw.rect(surface, (255, 255, 255, 60), surface.get_rect(), width=1)
    texte = police.render(LIBELLES_MODE_FORCE[mode_force_actuel], True, (255, 255, 255))
    surface.blit(texte, (largeur_bouton // 2 - texte.get_width() // 2, hauteur_bouton // 2 - texte.get_height() // 2))

    texture_id = mettre_a_jour_texture_surface("bouton_mode", surface)
    demarrer_overlay_2d()
    dessiner_quad_texture(texture_id, x, y, largeur_bouton, hauteur_bouton)
    terminer_overlay_2d()

    return pygame.Rect(x, y, largeur_bouton, hauteur_bouton)


def dessiner_apercu_camera(image_rgb):
    if image_rgb is None:
        return
    texture_id = mettre_a_jour_texture_image_rgb("camera", image_rgb)

    x = LARGEUR - LARGEUR_APERCU - 16
    y = HAUTEUR - HAUTEUR_APERCU - 16

    demarrer_overlay_2d()
    glDisable(GL_TEXTURE_2D)
    glColor4f(0.05, 0.05, 0.07, 0.9)
    glBegin(GL_QUADS)
    glVertex2f(x - 4, y - 4)
    glVertex2f(x + LARGEUR_APERCU + 4, y - 4)
    glVertex2f(x + LARGEUR_APERCU + 4, y + HAUTEUR_APERCU + 4)
    glVertex2f(x - 4, y + HAUTEUR_APERCU + 4)
    glEnd()
    glEnable(GL_TEXTURE_2D)
    dessiner_quad_texture(texture_id, x, y, LARGEUR_APERCU, HAUTEUR_APERCU)
    terminer_overlay_2d()


# ============================================================================
# PROGRAMME PRINCIPAL (thread principal : rendu 3D + série, jamais bloqué par la caméra)
# ============================================================================
def main():
    pygame.init()
    pygame.display.set_mode((LARGEUR, HAUTEUR), pygame.DOUBLEBUF | pygame.OPENGL, vsync=1)
    pygame.display.set_caption("Bras robotique - Vue 3D + Contrôle par gestes")
    police = pygame.font.SysFont("Consolas", 16) or pygame.font.SysFont("Arial", 16)

    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LINE_SMOOTH)
    configurer_lumiere()

    glMatrixMode(GL_PROJECTION)
    gluPerspective(45, LARGEUR / HAUTEUR, 0.1, 100.0)
    glMatrixMode(GL_MODELVIEW)

    print(f"Connexion au port série {PORT}...")
    ser = ouvrir_port_serie()
    print("Connecté." if ser else "Port série indisponible, nouvelle tentative en arrière-plan...")

    print("Démarrage du thread caméra/gestes...")
    thread_camera = ThreadCamera()
    thread_camera.start()

    print(
        "\nFlèches gauche/droite = sélectionner un servo | ESPACE = enregistrer le geste\n"
        "Suppr = effacer le geste sélectionné | M ou clic bouton = verrouiller le mode | Échap = quitte\n"
    )

    distance_camera = 12.0
    angle_horizontal = 45.0
    angle_vertical = 25.0
    en_rotation = False
    derniere_pos_souris = (0, 0)
    derniere_tentative_connexion = 0.0
    zone_bouton_mode = pygame.Rect(0, 0, 0, 0)
    dernier_envoi = 0.0

    horloge = pygame.time.Clock()
    en_cours = True

    while en_cours:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                en_cours = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    en_cours = False
                elif event.key == pygame.K_m:
                    cycler_mode_force(ser)
                elif event.key == pygame.K_LEFT:
                    thread_camera.selectionner_servo(-1)
                elif event.key == pygame.K_RIGHT:
                    thread_camera.selectionner_servo(1)
                elif event.key in (pygame.K_BACKSPACE, pygame.K_DELETE):
                    thread_camera.demander_effacement_geste()
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if zone_bouton_mode.collidepoint(pygame.mouse.get_pos()):
                    cycler_mode_force(ser)
                else:
                    en_rotation = True
                    derniere_pos_souris = pygame.mouse.get_pos()
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                en_rotation = False
            elif event.type == pygame.MOUSEMOTION and en_rotation:
                x, y = pygame.mouse.get_pos()
                dx = x - derniere_pos_souris[0]
                dy = y - derniere_pos_souris[1]
                angle_horizontal += dx * 0.4
                angle_vertical = max(-85, min(85, angle_vertical + dy * 0.4))
                derniere_pos_souris = (x, y)
            elif event.type == pygame.MOUSEWHEEL:
                distance_camera = max(3.0, min(40.0, distance_camera - event.y * 1.0))

        if pygame.key.get_pressed()[pygame.K_SPACE]:
            thread_camera.demander_enregistrement_geste()

        # ---- Connexion série (non bloquant, retente toutes les 2s si perdue) ----
        if ser is None and time.time() - derniere_tentative_connexion > 2.0:
            ser = ouvrir_port_serie()
            derniere_tentative_connexion = time.time()
        ser = lire_serie(ser)

        # ---- Récupère le dernier état calculé par le thread caméra (jamais bloquant) ----
        with thread_camera.verrou:
            angles_cibles = list(thread_camera.angles_cibles)
            geste_actuel = thread_camera.geste_actuel
            servo_actif = thread_camera.servo_actif
            servo_selectionne = thread_camera.servo_selectionne
            gestes_actuels = dict(thread_camera.gestes)
            image_apercu = thread_camera.image_apercu_rgb

        maintenant = time.time()
        if maintenant - dernier_envoi >= INTERVALLE_ENVOI:
            envoyer_angles(ser, angles_cibles)
            dernier_envoi = maintenant

        # ---- Rendu 3D (toujours fluide, jamais ralenti par la caméra) ----
        glClearColor(*COULEUR_FOND, 1)
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glLoadIdentity()

        rad_h = math.radians(angle_horizontal)
        rad_v = math.radians(angle_vertical)
        cam_x = distance_camera * math.cos(rad_v) * math.sin(rad_h)
        cam_y = distance_camera * math.cos(rad_v) * math.cos(rad_h)
        cam_z = distance_camera * math.sin(rad_v) + 2.0
        gluLookAt(cam_x, cam_y, cam_z, 0, 0, 2.0, 0, 0, 1)

        dessiner_sol()
        dessiner_axes()
        dessiner_bras()

        dessiner_hud(police, servo_selectionne, gestes_actuels, geste_actuel, servo_actif)
        zone_bouton_mode = dessiner_bouton_mode(police)
        dessiner_apercu_camera(image_apercu)

        pygame.display.flip()
        horloge.tick(60)

    thread_camera.arreter()
    if ser:
        ser.close()
    pygame.quit()


if __name__ == "__main__":
    main()
