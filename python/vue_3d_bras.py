"""
Vue 3D du bras robotique - version améliorée.

Nouveautés par rapport à la v1 :
    - Sphères aux articulations (rendu plus "mécanique", moins "tubes flottants")
    - Matériaux et éclairage plus doux (moins de couleurs criardes)
    - Anti-aliasing (lignes et bords plus lisses)
    - Panneau d'informations 2D superposé (angles en temps réel, mode actif,
      état des boutons) directement dans la fenêtre 3D
    - Grille de sol plus discrète + indicateur d'axes (rouge=X, vert=Y, bleu=Z)
    - Connexion série tolérante aux erreurs (reconnexion automatique si le port
      se libère puis redevient disponible)

Mapping des servos (confirmé) :
    servo[0] (pin 2) -> rotation de la base
    servo[1] (pin 3) -> épaule
    servo[2] (pin 4) -> coude
    servo[3] (pin 5) -> poignet
    servo[4] (pin 6) -> pince (ouverture/fermeture)

Format série attendu (une ligne, terminée par '\n'), envoyé par envoyerPC() :
    A0,A1,A2,A3,angle0,angle1,angle2,angle3,angle4,bouton1,bouton2

Contrôles :
    - Clic gauche + glisser : tourne la caméra autour du bras
    - Molette : zoom / dézoom
    - Échap ou fermeture de la fenêtre : quitte

Installation requise :
    pip install pygame PyOpenGL PyOpenGL_accelerate pyserial
"""

import math
import time

import pygame
import serial
from OpenGL.GL import *
from OpenGL.GLU import *

# ---------------- CONFIGURATION ----------------
PORT = "COM4"   # Change selon ton port (Linux/Mac : "/dev/ttyUSB0" ou "/dev/ttyACM0")
BAUD = 115200

LARGEUR, HAUTEUR = 1100, 750

# Longueurs des segments du bras (ajuste pour matcher tes vraies proportions)
LONGUEUR_BASE = 1.0
LONGUEUR_EPAULE = 2.5
LONGUEUR_COUDE = 2.2
LONGUEUR_POIGNET = 1.0
OUVERTURE_PINCE_MAX = 0.8

# Palette de couleurs (plus douce, cohérente)
COULEUR_FOND = (0.06, 0.07, 0.10)
COULEUR_SOCLE = (0.45, 0.47, 0.52)
COULEUR_EPAULE = (0.75, 0.30, 0.28)
COULEUR_COUDE = (0.27, 0.55, 0.78)
COULEUR_POIGNET = (0.36, 0.70, 0.46)
COULEUR_PINCE = (0.92, 0.68, 0.20)
COULEUR_ARTICULATION = (0.85, 0.85, 0.88)


# ---------------- ÉTAT GLOBAL ----------------
class EtatBras:
    def __init__(self):
        self.angle_base = 90.0
        self.angle_epaule = 90.0
        self.angle_coude = 90.0
        self.angle_poignet = 90.0
        self.angle_pince = 90.0
        self.bouton1 = 0
        self.bouton2 = 0
        self.joystick_raw = (512, 512, 512, 512)
        self.connecte = False
        self.derniere_reception = 0.0
        self.mode_reel = 0  # 0 = manuel, 1 = webcam (valeur RÉELLE envoyée par l'Arduino)
        self.avertissement_ancien_sketch_affiche = False
        self.avertissement_format_affiche = False


etat = EtatBras()

# Mode forcé choisi localement via le bouton ou le clavier : "AUTO", "MANUEL", "WEBCAM"
mode_force_actuel = "AUTO"
LIBELLES_MODE_FORCE = {"AUTO": "Auto", "MANUEL": "Forcer Manuel", "WEBCAM": "Forcer Webcam"}
COMMANDES_MODE_FORCE = {"AUTO": "A", "MANUEL": "M", "WEBCAM": "W"}


def ouvrir_port_serie():
    """Tente d'ouvrir le port série ; renvoie None en cas d'échec (sans planter)."""
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0)
        time.sleep(1.5)
        return ser
    except serial.SerialException:
        return None


def lire_serie(ser):
    """Lit une ligne série si disponible et met à jour l'état du bras."""
    if ser is None:
        return ser
    try:
        if ser.in_waiting > 0:
            ligne = ser.readline().decode(errors="ignore").strip()
            if ligne:
                parts = ligne.split(",")
                if len(parts) >= 12:
                    valeurs = list(map(int, parts))
                    etat.joystick_raw = tuple(valeurs[0:4])
                    etat.angle_base = valeurs[4]
                    etat.angle_epaule = valeurs[5]
                    etat.angle_coude = valeurs[6]
                    etat.angle_poignet = valeurs[7]
                    etat.angle_pince = valeurs[8]
                    etat.bouton1 = valeurs[9]
                    etat.bouton2 = valeurs[10]
                    etat.mode_reel = valeurs[11]
                    etat.connecte = True
                    etat.derniere_reception = time.time()
                elif len(parts) == 11:
                    # Compatibilité avec un .ino pas encore réuploadé (sans le champ mode)
                    if not etat.avertissement_ancien_sketch_affiche:
                        print(
                            "⚠️  Trame série à 11 champs détectée au lieu de 12 : "
                            "le sketch Arduino actuellement uploadé est l'ANCIENNE version "
                            "(sans le champ 'mode'). Réuploade controle_5_servos.ino pour "
                            "avoir le bouton de verrouillage de mode fonctionnel."
                        )
                        etat.avertissement_ancien_sketch_affiche = True
                    valeurs = list(map(int, parts))
                    etat.joystick_raw = tuple(valeurs[0:4])
                    etat.angle_base = valeurs[4]
                    etat.angle_epaule = valeurs[5]
                    etat.angle_coude = valeurs[6]
                    etat.angle_poignet = valeurs[7]
                    etat.angle_pince = valeurs[8]
                    etat.bouton1 = valeurs[9]
                    etat.bouton2 = valeurs[10]
                    etat.connecte = True
                    etat.derniere_reception = time.time()
                else:
                    if not etat.avertissement_format_affiche:
                        print(f"⚠️  Ligne série inattendue, ignorée : {ligne!r}")
                        etat.avertissement_format_affiche = True
        return ser
    except (ValueError, UnicodeDecodeError, serial.SerialException, OSError):
        etat.connecte = False
        try:
            ser.close()
        except Exception:
            pass
        return None


# ---------------- RENDU 3D ----------------
def couleur(c, alpha=1.0):
    glColor4f(c[0], c[1], c[2], alpha)


def dessiner_cylindre(rayon, longueur, segments=24):
    quad = gluNewQuadric()
    gluQuadricNormals(quad, GLU_SMOOTH)
    gluCylinder(quad, rayon, rayon * 0.88, longueur, segments, 4)
    gluDisk(quad, 0, rayon, segments, 1)
    glPushMatrix()
    glTranslatef(0, 0, longueur)
    gluDisk(quad, 0, rayon * 0.88, segments, 1)
    glPopMatrix()
    gluDeleteQuadric(quad)


def dessiner_articulation(rayon=0.32):
    """Petite sphère qui marque visuellement chaque pivot, pour un rendu plus mécanique."""
    couleur(COULEUR_ARTICULATION)
    quad = gluNewQuadric()
    gluQuadricNormals(quad, GLU_SMOOTH)
    gluSphere(quad, rayon, 20, 20)
    gluDeleteQuadric(quad)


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
    # ---- Socle fixe ----
    couleur(COULEUR_SOCLE)
    glPushMatrix()
    dessiner_cylindre(0.65, LONGUEUR_BASE)

    glTranslatef(0, 0, LONGUEUR_BASE)
    dessiner_articulation(0.4)

    # ---- Rotation de la base (servo[0]) ----
    glRotatef(etat.angle_base - 90, 0, 0, 1)

    # ---- Épaule (servo[1]) ----
    # Le segment est dessiné le long de l'axe Z local, qui est déjà vertical
    # à ce stade (aucune rotation parasite) : à 90°, il reste donc bien droit.
    glRotatef(etat.angle_epaule - 90, 1, 0, 0)
    couleur(COULEUR_EPAULE)
    dessiner_cylindre(0.34, LONGUEUR_EPAULE)
    glTranslatef(0, 0, LONGUEUR_EPAULE)
    dessiner_articulation(0.3)

    # ---- Coude (servo[2]) ----
    glRotatef(etat.angle_coude - 90, 1, 0, 0)
    couleur(COULEUR_COUDE)
    dessiner_cylindre(0.27, LONGUEUR_COUDE)
    glTranslatef(0, 0, LONGUEUR_COUDE)
    dessiner_articulation(0.24)

    # ---- Poignet (servo[3]) ----
    glRotatef(etat.angle_poignet - 90, 1, 0, 0)
    couleur(COULEUR_POIGNET)
    dessiner_cylindre(0.2, LONGUEUR_POIGNET)
    glTranslatef(0, 0, LONGUEUR_POIGNET)
    dessiner_articulation(0.18)

    # ---- Pince (servo[4]) ----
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
    """Petit repère d'axes près de l'origine : rouge=X, vert=Y, bleu=Z."""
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


# ---------------- PANNEAU D'INFORMATIONS 2D (HUD) ----------------
def construire_texture_hud(police):
    """Génère une texture OpenGL à partir d'un panneau de texte rendu par pygame."""
    lignes = [
        f"Mode actif : {'WEBCAM' if etat.mode_reel == 1 else 'MANUEL'}",
        f"Verrouillage : {LIBELLES_MODE_FORCE[mode_force_actuel]}",
        f"Connexion série : {'OK' if etat.connecte else 'absente'}",
        "",
        f"Base    (servo0) : {etat.angle_base:5.0f}°",
        f"Epaule  (servo1) : {etat.angle_epaule:5.0f}°",
        f"Coude   (servo2) : {etat.angle_coude:5.0f}°",
        f"Poignet (servo3) : {etat.angle_poignet:5.0f}°",
        f"Pince   (servo4) : {etat.angle_pince:5.0f}°",
        "",
        f"Bouton 1 (ouvre) : {'APPUYÉ' if etat.bouton1 else '-'}",
        f"Bouton 2 (ferme) : {'APPUYÉ' if etat.bouton2 else '-'}",
    ]

    largeur_panneau, hauteur_ligne = 320, 22
    surface = pygame.Surface((largeur_panneau, hauteur_ligne * len(lignes) + 16), pygame.SRCALPHA)
    surface.fill((10, 12, 16, 180))

    y = 8
    for ligne in lignes:
        couleur_texte = (235, 235, 240)
        if "MANUEL" in ligne:
            couleur_texte = (240, 180, 80)
        elif "WEBCAM" in ligne:
            couleur_texte = (120, 220, 140)
        elif "APPUYÉ" in ligne:
            couleur_texte = (120, 220, 140)
        texte_rendu = police.render(ligne, True, couleur_texte)
        surface.blit(texte_rendu, (10, y))
        y += hauteur_ligne

    donnees = pygame.image.tostring(surface, "RGBA", True)
    largeur, hauteur = surface.get_size()

    texture_id = glGenTextures(1)
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, largeur, hauteur, 0, GL_RGBA, GL_UNSIGNED_BYTE, donnees)

    return texture_id, largeur, hauteur


def dessiner_bouton_mode(police):
    """Dessine le bouton de verrouillage de mode en haut à droite et renvoie son rectangle cliquable."""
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

    donnees = pygame.image.tostring(surface, "RGBA", True)
    texture_id = glGenTextures(1)
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, largeur_bouton, hauteur_bouton, 0, GL_RGBA, GL_UNSIGNED_BYTE, donnees)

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
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glColor4f(1, 1, 1, 1)

    glBegin(GL_QUADS)
    glTexCoord2f(0, 1); glVertex2f(x, y)
    glTexCoord2f(1, 1); glVertex2f(x + largeur_bouton, y)
    glTexCoord2f(1, 0); glVertex2f(x + largeur_bouton, y + hauteur_bouton)
    glTexCoord2f(0, 0); glVertex2f(x, y + hauteur_bouton)
    glEnd()

    glDisable(GL_TEXTURE_2D)
    glDisable(GL_BLEND)
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)
    glDeleteTextures([texture_id])

    glPopMatrix()
    glMatrixMode(GL_PROJECTION)
    glPopMatrix()
    glMatrixMode(GL_MODELVIEW)

    return pygame.Rect(x, y, largeur_bouton, hauteur_bouton)


def cycler_mode_force(ser):
    """Passe au mode forcé suivant (Auto -> Manuel -> Webcam -> Auto...) et informe l'Arduino."""
    global mode_force_actuel
    ordre = ["AUTO", "MANUEL", "WEBCAM"]
    mode_force_actuel = ordre[(ordre.index(mode_force_actuel) + 1) % len(ordre)]
    if ser is not None:
        try:
            ser.write((COMMANDES_MODE_FORCE[mode_force_actuel] + "\n").encode("utf-8"))
        except serial.SerialException:
            pass


def dessiner_hud(police):
    """Dessine le panneau d'informations en overlay 2D, par-dessus la scène 3D."""
    texture_id, largeur, hauteur = construire_texture_hud(police)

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
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glColor4f(1, 1, 1, 1)

    marge = 16
    glBegin(GL_QUADS)
    glTexCoord2f(0, 1); glVertex2f(marge, marge)
    glTexCoord2f(1, 1); glVertex2f(marge + largeur, marge)
    glTexCoord2f(1, 0); glVertex2f(marge + largeur, marge + hauteur)
    glTexCoord2f(0, 0); glVertex2f(marge, marge + hauteur)
    glEnd()

    glDisable(GL_TEXTURE_2D)
    glDisable(GL_BLEND)
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)

    glDeleteTextures([texture_id])

    glPopMatrix()
    glMatrixMode(GL_PROJECTION)
    glPopMatrix()
    glMatrixMode(GL_MODELVIEW)


def main():
    pygame.init()
    pygame.display.set_mode(
        (LARGEUR, HAUTEUR),
        pygame.DOUBLEBUF | pygame.OPENGL,
        vsync=1,
    )
    pygame.display.set_caption("Bras robotique - Vue 3D temps réel")
    police = pygame.font.SysFont("Consolas", 16) or pygame.font.SysFont("Arial", 16)

    glEnable(GL_DEPTH_TEST)
    glEnable(GL_MULTISAMPLE)  # anti-aliasing si supporté par le pilote graphique
    glEnable(GL_LINE_SMOOTH)
    configurer_lumiere()

    glMatrixMode(GL_PROJECTION)
    gluPerspective(45, LARGEUR / HAUTEUR, 0.1, 100.0)
    glMatrixMode(GL_MODELVIEW)

    print(f"Connexion au port série {PORT}...")
    ser = ouvrir_port_serie()
    if ser:
        print("Connecté.")
    else:
        print("Port série indisponible pour l'instant, nouvelle tentative en arrière-plan...")

    distance_camera = 12.0
    angle_horizontal = 45.0
    angle_vertical = 25.0
    en_rotation = False
    derniere_pos_souris = (0, 0)
    derniere_tentative_connexion = 0.0
    zone_bouton_mode = pygame.Rect(0, 0, 0, 0)

    horloge = pygame.time.Clock()
    en_cours = True

    while en_cours:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                en_cours = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                en_cours = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_m:
                cycler_mode_force(ser)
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

        # Tente une reconnexion automatique si le port s'est perdu
        if ser is None and time.time() - derniere_tentative_connexion > 2.0:
            ser = ouvrir_port_serie()
            derniere_tentative_connexion = time.time()

        ser = lire_serie(ser)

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
        dessiner_hud(police)
        zone_bouton_mode = dessiner_bouton_mode(police)

        pygame.display.flip()
        horloge.tick(60)

    if ser:
        ser.close()
    pygame.quit()


if __name__ == "__main__":
    main()
