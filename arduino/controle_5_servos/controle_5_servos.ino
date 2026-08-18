/*
  ============================================================================
  CONTRÔLE D'UN BRAS ROBOTIQUE À 5 SERVOMOTEURS
  ============================================================================
  Fonctionnalités :
    1. Contrôle manuel par 2 joysticks (4 axes -> servos 0 à 3) + 2 boutons
       (pince servo[4] : pin 7 ouvre, pin 8 ferme)
    2. Contrôle automatique par webcam (PC envoie les 5 angles en série),
       avec bascule automatique si le PC arrête d'envoyer des données
    3. Renvoi en continu de l'état complet vers le PC, pour affichage dans
       une interface Python (barres de servos, joysticks animés, vue 3D...)

  Mapping des servos :
    servo[0] (pin 2) -> rotation de la base
    servo[1] (pin 3) -> épaule
    servo[2] (pin 4) -> coude
    servo[3] (pin 5) -> poignet
    servo[4] (pin 6) -> pince (ouverture/fermeture, pilotée par les boutons)

  Axes joystick :
    A0, A1 -> joystick 1 (X, Y) -> servo[0], servo[1]
    A2, A3 -> joystick 2 (X, Y) -> servo[2], servo[3]

  Boutons :
    pin 7 maintenu -> ouvre la pince (servo[4], angle augmente)
    pin 8 maintenu -> ferme la pince (servo[4], angle diminue)
  ============================================================================
*/

#include <Servo.h>

// ---------- CONFIGURATION DES SERVOMOTEURS ----------
const int NB_SERVOS = 5;
const int pinsServos[NB_SERVOS] = {2, 3, 4, 5, 6}; // pins 2 à 6
Servo servos[NB_SERVOS];

// ---------- CONFIGURATION DES JOYSTICKS (AXES) ----------
// Joystick 1 -> servo[0] (base) et servo[1] (épaule)
// Joystick 2 -> servo[2] (coude) et servo[3] (poignet)
// Le servo[4] (pince, pin 6) est contrôlé par les boutons, pas par un axe.
const int NB_AXES = 4;
const int pinsAxes[NB_AXES] = {A0, A1, A2, A3};

// ---------- CONFIGURATION DES BOUTONS ----------
const int NB_BOUTONS = 2;
const int pinsBoutons[NB_BOUTONS] = {7, 8};
// Bouton 0 (pin 7) maintenu -> augmente l'angle du servo[4] (ouvre la pince)
// Bouton 1 (pin 8) maintenu -> diminue l'angle du servo[4] (ferme la pince)
const int INDEX_SERVO_BOUTONS = 4; // servo[4] = pin 6 = pince

// ---------- PARAMÈTRES DE CONTRÔLE MANUEL ----------
const int VALEUR_CENTRE = 512;     // valeur analogique au repos (0-1023)
const int ZONE_MORTE = 40;         // tolérance autour du centre pour ignorer le bruit
const float VITESSE_MAX = 0.06;    // degrés par milliseconde au déplacement max du joystick
const float VITESSE_BOUTON = 0.06; // degrés par milliseconde quand un bouton est maintenu
const int INTERVALLE_MAJ = 15;     // ms entre deux mises à jour (contrôle fluide et précis)

// ---------- CONFIGURATION DU CONTRÔLE PAR WEBCAM (PC -> Arduino) ----------
// Le PC analyse les mouvements du bras (ex: MediaPipe) et envoie une ligne
// du type "90,45,120,60,30\n" = un angle par servo (0 à 4), séparés par des virgules.
const unsigned long DELAI_TIMEOUT_WEBCAM = 500; // ms sans donnée -> retour au contrôle manuel
const float LISSAGE_WEBCAM = 0.15; // 0.0 = ne bouge pas, 1.0 = saute instantanément à la cible

// Mode forcé depuis le PC (commande série à 1 caractère) :
//   'M' -> force le mode manuel (ignore la webcam même si elle envoie des angles)
//   'W' -> force le mode webcam (même s'il n'y a plus de données récentes)
//   'A' -> repasse en mode automatique normal (bascule selon le timeout)
enum ModeForce { AUTO, FORCE_MANUEL, FORCE_WEBCAM };
ModeForce modeForce = AUTO;

// ---------- CONFIGURATION DE L'ENVOI D'ÉTAT (Arduino -> PC) ----------
const unsigned long INTERVALLE_ENVOI_PC = 20; // ms entre deux envois d'état (~50 fois/seconde)
unsigned long dernierEnvoiPC = 0;

// ---------- VARIABLES D'ÉTAT ----------
float anglesServos[NB_SERVOS];        // angle réel actuel de chaque servo
float anglesCiblesWebcam[NB_SERVOS];  // dernières valeurs reçues du PC (mode webcam)
unsigned long dernierTemps = 0;
unsigned long dernierMessageWebcam = 0; // millis() du dernier message série reçu du PC
bool modeWebcamActif = false;
String tamponSerie = ""; // accumule les caractères reçus jusqu'au '\n'

void setup() {
  Serial.begin(115200);

  // Attache chaque servo à son pin et le place au neutre (90°)
  for (int i = 0; i < NB_SERVOS; i++) {
    servos[i].attach(pinsServos[i]);
    anglesServos[i] = 90.0;
    anglesCiblesWebcam[i] = 90.0;
    servos[i].write((int)anglesServos[i]);
  }

  // Configure les boutons en entrée avec résistance de tirage interne
  for (int i = 0; i < NB_BOUTONS; i++) {
    pinMode(pinsBoutons[i], INPUT_PULLUP);
  }

  dernierTemps = millis();
}

void loop() {
  unsigned long maintenant = millis();
  unsigned long deltaTemps = maintenant - dernierTemps;

  lireDonneesWebcam(); // vérifie en permanence si le PC envoie des angles ou une commande de mode

  // Détermine le mode actif : le mode forcé a toujours priorité sur la détection automatique
  if (modeForce == FORCE_MANUEL) {
    modeWebcamActif = false;
  } else if (modeForce == FORCE_WEBCAM) {
    modeWebcamActif = true;
  } else {
    modeWebcamActif = (maintenant - dernierMessageWebcam) < DELAI_TIMEOUT_WEBCAM;
  }

  // Mise à jour à intervalle régulier pour un contrôle stable et précis
  if (deltaTemps >= INTERVALLE_MAJ) {
    if (modeWebcamActif) {
      // Le PC a la priorité : on lisse le mouvement vers les angles reçus
      for (int i = 0; i < NB_SERVOS; i++) {
        appliquerAngleWebcam(i);
      }
    } else {
      // Pas de données webcam récentes -> contrôle manuel (joysticks + boutons)
      for (int i = 0; i < NB_AXES; i++) {
        majServoDepuisJoystick(i, deltaTemps);
      }
      majServoDepuisBoutons(deltaTemps);
    }
    dernierTemps = maintenant;
  }

  // Envoie l'état complet vers le PC à intervalle régulier (non bloquant)
  if (maintenant - dernierEnvoiPC >= INTERVALLE_ENVOI_PC) {
    envoyerPC();
    dernierEnvoiPC = maintenant;
  }
}

// ============================================================================
// CONTRÔLE MANUEL : JOYSTICKS
// ============================================================================
void majServoDepuisJoystick(int index, unsigned long deltaTemps) {
  int valeurBrute = analogRead(pinsAxes[index]);
  int ecart = valeurBrute - VALEUR_CENTRE;

  // Si le joystick est dans la zone morte (au centre), on ne touche pas à l'angle :
  // le servo reste figé exactement là où il était.
  if (abs(ecart) <= ZONE_MORTE) {
    return;
  }

  int ecartUtile;
  float maxEcart = 512.0 - ZONE_MORTE;
  if (ecart > 0) {
    ecartUtile = ecart - ZONE_MORTE;
  } else {
    ecartUtile = ecart + ZONE_MORTE;
  }
  float facteur = constrain((float)ecartUtile / maxEcart, -1.0, 1.0);

  float variation = facteur * VITESSE_MAX * deltaTemps;

  anglesServos[index] += variation;
  anglesServos[index] = constrain(anglesServos[index], 0.0, 180.0);

  servos[index].write((int)round(anglesServos[index]));
}

// ============================================================================
// CONTRÔLE MANUEL : BOUTONS (PINCE)
// ============================================================================
void majServoDepuisBoutons(unsigned long deltaTemps) {
  bool boutonAugmente = (digitalRead(pinsBoutons[0]) == LOW); // pin 7 -> ouvre
  bool boutonDiminue  = (digitalRead(pinsBoutons[1]) == LOW); // pin 8 -> ferme

  if (boutonAugmente && !boutonDiminue) {
    anglesServos[INDEX_SERVO_BOUTONS] += VITESSE_BOUTON * deltaTemps;
  } else if (boutonDiminue && !boutonAugmente) {
    anglesServos[INDEX_SERVO_BOUTONS] -= VITESSE_BOUTON * deltaTemps;
  }
  // Si aucun bouton, ou les deux à la fois, on ne touche pas à l'angle.

  anglesServos[INDEX_SERVO_BOUTONS] = constrain(anglesServos[INDEX_SERVO_BOUTONS], 0.0, 180.0);
  servos[INDEX_SERVO_BOUTONS].write((int)round(anglesServos[INDEX_SERVO_BOUTONS]));
}

// ============================================================================
// CONTRÔLE AUTOMATIQUE : RÉCEPTION DES ANGLES WEBCAM DEPUIS LE PC
// ============================================================================
void lireDonneesWebcam() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      traiterLigneWebcam(tamponSerie);
      tamponSerie = "";
    } else if (c != '\r') {
      tamponSerie += c;
    }
  }
}

void traiterLigneWebcam(String ligne) {
  ligne.trim();

  // Commande de mode à 1 caractère, plutôt qu'une trame d'angles
  if (ligne.length() == 1) {
    char commande = ligne.charAt(0);
    if (commande == 'M' || commande == 'm') {
      modeForce = FORCE_MANUEL;
      return;
    } else if (commande == 'W' || commande == 'w') {
      modeForce = FORCE_WEBCAM;
      return;
    } else if (commande == 'A' || commande == 'a') {
      modeForce = AUTO;
      return;
    }
  }

  int valeurs[NB_SERVOS];
  int index = 0;
  int depart = 0;

  for (int i = 0; i <= ligne.length(); i++) {
    if (i == ligne.length() || ligne.charAt(i) == ',') {
      if (index < NB_SERVOS) {
        valeurs[index] = ligne.substring(depart, i).toInt();
        index++;
      }
      depart = i + 1;
    }
  }

  // On ne valide la trame que si elle contient bien les 5 valeurs attendues
  if (index == NB_SERVOS) {
    for (int i = 0; i < NB_SERVOS; i++) {
      anglesCiblesWebcam[i] = constrain(valeurs[i], 0, 180);
    }
    dernierMessageWebcam = millis();
  }
}

void appliquerAngleWebcam(int index) {
  float difference = anglesCiblesWebcam[index] - anglesServos[index];
  anglesServos[index] += difference * LISSAGE_WEBCAM;
  anglesServos[index] = constrain(anglesServos[index], 0.0, 180.0);
  servos[index].write((int)round(anglesServos[index]));
}

// ============================================================================
// ENVOI DE L'ÉTAT COMPLET VERS LE PC (pour l'interface Python / vue 3D)
// ============================================================================
// Format envoyé (une ligne, terminée par '\n') :
//   A0,A1,A2,A3,angle0,angle1,angle2,angle3,angle4,bouton1,bouton2,mode
//   mode : 0 = manuel, 1 = webcam (reflète l'état RÉEL, y compris si forcé)
void envoyerPC() {
  for (int i = 0; i < NB_AXES; i++) {
    Serial.print(analogRead(pinsAxes[i]));
    Serial.print(",");
  }

  for (int i = 0; i < NB_SERVOS; i++) {
    Serial.print((int)anglesServos[i]);
    Serial.print(",");
  }

  Serial.print(digitalRead(pinsBoutons[0]) == LOW);
  Serial.print(",");
  Serial.print(digitalRead(pinsBoutons[1]) == LOW);
  Serial.print(",");
  Serial.println(modeWebcamActif ? 1 : 0);
}
