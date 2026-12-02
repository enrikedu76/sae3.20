// Tumbller : equilibrage autonome + reprise lorsque le robot est remis droit

#include <Arduino.h>       
#include <Wire.h>          
#include <avr/interrupt.h> 



// 1. CONFIGURATION DES BROCHES


// sens de rotation du moteur gauche
#define AIN1 7

// Commande PWM du moteur gauche
#define PWMA_LEFT 5

//sens de rotation du moteur droit
#define BIN1 12

// Commande PWM du moteur droit
#define PWMB_RIGHT 6

// Activation du driver moteur - permet au moteur d'utiliser les valeurs du dessus
#define STBY_PIN 8

// Entrée de l'encodeur gauche - calcul vitesse du robot
#define ENCODER_LEFT_A_PIN 2

// Adresse I2C du capteur MPU6050 - calcul inclinaison
#define MPU_ADDR 0x68


// 2. MODES DE FONCTIONNEMENT DU ROBOT


// STANDBY : robot prêt à fonctionner
// STOP    : robot arrêté après mis à plat
// START   : phase de démarrage

enum MOTION_MODE { STANDBY, STOP, START };

// Au démarrage, le robot passe en mode START
volatile MOTION_MODE motion_mode = START;



// 3. COMMUNICATION AVEC LE MPU6050

// Fonction permettant d'écrire une valeur dans un registre du MPU6050
void mpuWrite(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);   // Adresse du registre
  Wire.write(value); // Valeur à enregistrer

  Wire.endTransmission();
}


// Initialisation du MPU6050
void mpuInit() {

  // Réveil du capteur et sélection de la PLL du gyroscope X
  mpuWrite(0x6B, 0x01);

  // Configuration du gyroscope : +/- 250 degrés/seconde
  mpuWrite(0x1B, 0x00);

  // Configuration de l'accéléromètre : +/- 2 g
  mpuWrite(0x1C, 0x00);
}


// Lecture des données du MPU6050
// Les valeurs récupérées sont :
// ax, ay, az : accélérations sur les trois axes
// gx, gy, gz : vitesses angulaires sur les trois axes

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {

  Wire.beginTransmission(MPU_ADDR);

  // Premier registre de lecture : accélération X
  Wire.write(0x3B);

  // Envoi de la demande de lecture
  if (Wire.endTransmission(false) != 0) return false;

  // Lecture des 14 octets du capteur
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14)
    return false;

  int16_t v[7];

  // Reconstruction des valeurs sur 16 bits
  for (uint8_t i = 0; i < 7; ++i) {

    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();

    v[i] = (int16_t)((uint16_t)hi << 8 | lo);
  }

  // Attribution des valeurs aux différents axes
  ax = v[0];
  ay = v[1];
  az = v[2];

  // v[3] correspond à la température, non utilisée
  gx = v[4];
  gy = v[5];
  gz = v[6];

  return true;
}


// 4. FILTRE DE KALMAN

// Le filtre de Kalman permet d'obtenir une estimation plus fiable
// de l'angle d'inclinaison du robot.
//
// Il combine deux informations :
// - L'accéléromètre : mesure l'inclinaison
// - Le gyroscope : mesure la vitesse de rotation
// Le filtre combine ces deux mesures pour estimer l'angle du robot.

class KalmanFilter {

public:

  float Gyro_x, Gyro_z;

  // Angle estimé du robot
  float angle = 0;

  void update(int16_t ax, int16_t ay, int16_t az,
              int16_t gx, int16_t gz);

private:

  // Estimation du biais du gyroscope
  float q_bias = 0;

  // Matrice de covariance du filtre
  float P[2][2] = {{1,0},{0,1}};
};


// Mise à jour du filtre de Kalman
void KalmanFilter::update(int16_t ax, int16_t ay, int16_t az,
                          int16_t gx, int16_t gz) {

  // Période d'échantillonnage : 5 ms
  const float dt = 0.005f;

  // Paramètres du filtre
  const float QA = 0.001f;
  const float QG = 0.005f;
  const float RA = 0.5f;

  // Calcul de l'angle mesuré par l'accéléromètre
  float measured = atan2((float)ay, (float)az) * 57.3f;

  // Conversion de la mesure du gyroscope en degrés/seconde
  // 131 correspond à la sensibilité du gyroscope configuré à +/- 250°/s
  Gyro_x = (gx - 128.1f) / 131.0f;

  // Calcul de la vitesse angulaire corrigée du biais
  float rate = Gyro_x - q_bias;

  // Prédiction de l'angle par intégration du gyroscope
  angle += rate * dt;

  // Calcul de l'erreur entre les deux mesures
  float error = measured - angle;

  // Prédiction de la covariance
  float p00 = P[0][0] + (QA - P[0][1] - P[1][0]) * dt;
  float p01 = P[0][1] - P[1][1] * dt;
  float p10 = P[1][0] - P[1][1] * dt;
  float p11 = P[1][1] + QG * dt;

  // Calcul des gains de Kalman
  float k0 = p00 / (RA + p00);
  float k1 = p10 / (RA + p00);

  // Mise à jour de la covariance
  P[0][0] = p00 - k0 * p00;
  P[0][1] = p01 - k0 * p01;
  P[1][0] = p10 - k1 * p00;
  P[1][1] = p11 - k1 * p01;

  // Correction de l'angle estimé
  angle += k0 * error;

  // Correction du biais du gyroscope
  q_bias += k1 * error;

  // Vitesse angulaire sur l'axe Z
  Gyro_z = -gz / 131.0f;
}


// 5. VARIABLES GLOBALES

// Création de l'objet filtre de Kalman
KalmanFilter kalman;

// Variables de mesure du MPU6050
int16_t ax, ay, az, gx, gy, gz;


// Compteurs des encodeurs
// volatile indique que ces variables peuvent être modifiées
// à tout moment par les interruptions.

volatile unsigned long encL = 0, encR = 0;

// Vitesses calculées à partir des encodeurs
int encSpeedL = 0;
int encSpeedR = 0;

int speedPeriod = 0;


// Gains de la régulation d'équilibre
double kp_balance = 55;
double kd_balance = 0.75;

// Gains de la régulation de vitesse
double kp_speed = 10;
double ki_speed = 0.26;

// Gain de la régulation de direction
double kd_turn = 0.5;


// Angle de référence pour l'équilibre
double angle_zero = 0;

// Vitesse angulaire de référence
double angular_velocity_zero = 0;


// Sorties des régulateurs
double speedOutput = 0;
double turnOutput = 0;

// Accumulation de l'erreur de vitesse
double speedIntegral = 0;


// Variables du filtre de vitesse
double speedFilter = 0;
double oldSpeedFilter = 0;


// Consignes de vitesse et de direction
int targetSpeed = 0;
int targetTurn = 0;


// Commandes des moteurs
double pwmL = 0;
double pwmR = 0;


// Angle actuel du robot
float balanceAngle = 0;


// Limites d'inclinaison autorisées
// Si l'angle dépasse ces valeurs, le robot passe en STOP.

const int8_t angleMin = -22;
const int8_t angleMax = 22;


// 6. ARRÊT DES MOTEURS


void carStop() {

  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);

  // Activation du driver moteur
  digitalWrite(STBY_PIN, HIGH);

  // Arrêt des moteurs
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// 7. FONCTION PRINCIPALE D'ÉQUILIBRAGE


// Cette fonction est exécutée toutes les 5 ms.
//
// Elle réalise les opérations suivantes :
// 1. Lecture des encodeurs.
// 2. Lecture du MPU6050.
// 3. Calcul de l'angle avec le filtre de Kalman.
// 4. Vérification de la position verticale.
// 5. Calcul des corrections d'équilibre.
// 6. Calcul des corrections de vitesse et de direction.
// 7. Commande des moteurs.

void balanceCar() {

  // Autorisation des interruptions
  sei();

  // Récupération des impulsions des encodeurs
  // Le signe dépend du sens de rotation des moteurs.

  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;

  // Remise à zéro des compteurs instantanés
  encL = encR = 0;


  // Lecture du MPU6050
  // Si la lecture échoue, les moteurs sont arrêtés.

  if (!mpuRead(ax, ay, az, gx, gy, gz)) {
    carStop();
    return;
  }


  // Mise à jour du filtre de Kalman
  kalman.update(ax, ay, az, gx, gz);

  // Récupération de l'angle estimé
  balanceAngle = kalman.angle;


  // 8. DÉTECTION DU RETOUR EN POSITION VERTICALE-

  // Ce compteur mesure le temps pendant lequel le robot reste droit.
  // La fonction balanceCar() étant appelée toutes les 5 ms 
  // 100 x 5 ms = 500 ms = 0,5 seconde.
  // Le robot doit rester entre -8° et +8° pendant toute cette durée
  // pour autoriser la reprise automatique.

  static uint8_t uprightTicks = 0;

  if (motion_mode == STOP) {

    // Vérification de l'angle du robot
    if (balanceAngle >= -8 && balanceAngle <= 8) {

      // Incrémentation du compteur
      if (uprightTicks < 100)
        ++uprightTicks;

      // Si le robot reste droit pendant 0,5 seconde
      if (uprightTicks >= 100) {

        // Réinitialisation des régulateurs
        speedIntegral = speedFilter = oldSpeedFilter = 0;

        speedOutput = turnOutput = 0;

        // Remise à zéro des consignes et compteurs de vitesse
        targetSpeed = encSpeedL = encSpeedR = 0;

        // Réinitialisation du compteur de position verticale
        uprightTicks = 0;

        // Autorisation de reprendre l'équilibrage
        motion_mode = STANDBY;
      }

    } else {

      // Si le robot n'est plus droit, le compteur revient à zéro.
      uprightTicks = 0;
    }

  } else {

    // Hors du mode STOP, le compteur est réinitialisé.
    uprightTicks = 0;
  }

  // 9. CALCUL DE LA CORRECTION D'ÉQUILIBRE
  // kp_balance : corrige l'écart entre l'angle actuel et l'angle de référence.
  // kd_balance : amortit les mouvements en tenant compte de la vitesse angulaire mesurée par le gyroscope.

  double balanceOutput =
      kp_balance * (balanceAngle - angle_zero)
    + kd_balance * (kalman.Gyro_x - angular_velocity_zero);


  // 10. RÉGULATION DE LA VITESSE ET DE LA DIRECTION

  // Le calcul de vitesse est réalisé toutes les 8 périodes d'équilibrage.
  // 8 x 5 ms = 40 ms.

  if (++speedPeriod >= 8) {

    speedPeriod = 0;

    // Calcul de la vitesse moyenne des deux roues
    double carSpeed = (encSpeedL + encSpeedR) * 0.5;

    // Réinitialisation des compteurs
    encSpeedL = encSpeedR = 0;

    // Filtrage de la vitesse pour réduire les variations de mesure
    speedFilter = oldSpeedFilter * 0.7 + carSpeed * 0.3;

    oldSpeedFilter = speedFilter;


    // Calcul de l'intégrale de l'erreur de vitesse
    // La fonction constrain limite l'intégrale entre -3000 et +3000
    // pour éviter une accumulation excessive.

    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000,
      3000
    );


    // Calcul de la correction de vitesse
    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;


    // Calcul de la correction de direction
    turnOutput = targetTurn + kd_turn * kalman.Gyro_z;
  }

  // 11. CALCUL DES COMMANDES DES MOTEURS

  // Combinaison des corrections :
  // balanceOutput : maintien de l'équilibre
  // speedOutput   : correction de la vitesse
  // turnOutput    : correction de la direction
  // Les corrections de direction sont opposées sur les deux moteurs.

  pwmL = constrain(
    balanceOutput - speedOutput - turnOutput,
    -255,
    255
  );

  pwmR = constrain(
    balanceOutput - speedOutput + turnOutput,
    -255,
    255
  );

  // 13. DÉTECTION mis à terre
  // Si le robot dépasse les limites d'inclinaison autorisées,
  // il passe automatiquement en mode STOP.

  if (motion_mode != START && motion_mode != STOP &&
      (balanceAngle < angleMin || balanceAngle > angleMax)) {

    motion_mode = STOP;

    // Arrêt immédiat des moteurs
    carStop();
  }

  // 13. GESTION DU MODE STOP--

  // Lorsque le robot est en mode STOP :
  // - la consigne de vitesse est annulée ;
  // - l'intégrale de vitesse est remise à zéro ;
  // - les commandes PWM sont annulées ;
  // - les moteurs restent arrêtés.
  // La reprise est autorisée uniquement après validation du maintien en position verticale.

  if (motion_mode == STOP) {

    speedIntegral = 0;
    targetSpeed = 0;

    pwmL = pwmR = 0;

    carStop();

    return;
  }

  // 14. COMMANDE FINALE DES MOTEURS
  
  // Le signe de la commande PWM détermine le sens de rotation.
  // La valeur absolue détermine la vitesse du moteur.

  // Moteur gauche
  digitalWrite(AIN1, pwmL < 0);

  analogWrite(
    PWMA_LEFT,
    (int)(pwmL < 0 ? -pwmL : pwmL)
  );


  // Moteur droit
  digitalWrite(BIN1, pwmR < 0);

  analogWrite(
    PWMB_RIGHT,
    (int)(pwmR < 0 ? -pwmR : pwmR)
  );
}


// 15. INTERRUPTION DE L'ENCODEUR GAUCHE

// Cette fonction est appelée à chaque changement d'état de l'encodeur gauche.
// Elle incrémente le compteur d'impulsions.

void encoderLeft() {
  ++encL;
}


// 16. CONFIGURATION DU TIMER2

// Le Timer2 sert de base de temps pour l'équilibrage.
// Une interruption est déclenchée environ toutes les 1 ms.
// Après 5 interruptions, balanceCar() est exécutée.
// Période visée : 5 ms, soit 200 Hz.

volatile uint8_t timerTicks = 0;


void setupBalanceTimer() {

  // Mode normal du Timer2
  TCCR2A = 0;

  // Prédiviseur de 64
  TCCR2B = _BV(CS22);

  // Valeur initiale du compteur
  TCNT2 = 6;

  // Activation de l'interruption de débordement
  TIMSK2 |= _BV(TOIE2);
}


// Interruption du Timer2
ISR(TIMER2_OVF_vect) {

  // Rechargement du compteur
  TCNT2 = 6;

  // Appel de l'équilibrage toutes les 5 interruptions
  if (++timerTicks >= 5) {

    timerTicks = 0;

    balanceCar();
  }
}


// 17. INTERRUPTION DE L'ENCODEUR DROIT


// Cette interruption détecte les changements d'état de la broche D4.
// Chaque transition détectée incrémente le compteur de l'encodeur droit.

ISR(PCINT2_vect) {

  static uint8_t previous = 0;

  // Lecture de l'état de la broche PD4
  uint8_t current = PIND & _BV(PD4);

  // Détection d'un changement d'état
  if (current != previous) {

    ++encR;

    previous = current;
  }
}



// 18. VARIABLES DE DÉMARRAGE

// Mémorisation du temps de démarrage
unsigned long startTime;

// Indique si la vérification initiale a déjà été réalisée
bool startupChecked = false;


// 19. INITIALISATION DU ROBOT : SETUP()

void setup() {

  // Configuration des broches des moteurs en sorties
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);

  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);

  pinMode(STBY_PIN, OUTPUT);


  // Arrêt des moteurs lors du démarrage
  carStop();


  // Initialisation de la communication I2C
  Wire.begin();

  // Initialisation du MPU6050
  mpuInit();


  // Activation de l'interruption de l'encodeur gauche
  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_A_PIN),
    encoderLeft,
    CHANGE
  );


  // Activation des interruptions par changement d'état du port D
  PCICR |= _BV(PCIE2);

  // Sélection de la broche PD4 pour l'encodeur droit
  PCMSK2 |= _BV(PCINT20);


  // Mémorisation du temps de démarrage
  startTime = millis();


  // Démarrage du Timer2
  setupBalanceTimer();
}


// 20. BOUCLE PRINCIPALE : LOOP()


// La régulation du robot est réalisée par les interruptions du Timer2.
// La boucle loop() sert uniquement à effectuer une vérification
// deux secondes après le démarrage.

void loop() {

  // Attendre 2 secondes après la mise sous tension
  if (!startupChecked && millis() - startTime >= 2000) {

    startupChecked = true;


    // Vérification de l'angle du robot
    if (balanceAngle >= angleMin && balanceAngle <= angleMax) {

      // Si le robot est suffisamment droit :
      // remise à zéro de l'intégrale et de la consigne de vitesse.

      speedIntegral = 0;
      targetSpeed = 0;

      // Passage en mode attente
      motion_mode = STANDBY;

    } else {

      // Si le robot est trop incliné :
      // passage en mode STOP et arrêt des moteurs.

      motion_mode = STOP;

      carStop();
    }
  }
}
