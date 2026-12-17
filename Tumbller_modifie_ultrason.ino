
// Tumbller : equilibrage autonome + redressement par balancier avec S2
// Arduino Uno / ATmega328P - MPU6050 - driver moteur double

#include <Arduino.h>
#include <Wire.h>
#include <avr/interrupt.h>

#define AIN1 7
#define PWMA_LEFT 5
#define BIN1 12
#define PWMB_RIGHT 6
#define STBY_PIN 8
#define ENCODER_LEFT_A_PIN 2
#define S2_BUTTON_PIN 10
#define MPU_ADDR 0x68

// Capteur ultrason du Tumbller (d'apres Tumbller/Pins.h dans le ZIP)
#define ULTRASONIC_TRIG_PIN 11
#define ULTRASONIC_ECHO_PIN A3

// Avance moderee : la consigne est exprimee dans l'unite des encodeurs
// utilisee par le regulateur de vitesse (20 est une valeur prudente).
const int forwardSpeed = 28;

// Seuils avec hysteresis pour eviter les changements d'etat repetes.
const float obstacleStopDistance = 5.0f;
const float obstacleResumeDistance = 12.0f;
const unsigned long ultrasonicPeriodMs = 60;
const unsigned long ultrasonicTimeoutUs = 25000;

float ultrasonicDistanceCm = 0.0f;
bool obstacleDetected = false;
unsigned long lastUltrasonicReadMs = 0;

// Differents modes de fonctionnement du robot
enum MOTION_MODE {
  STANDBY,       // Equilibrage normal
  STOP,          // Moteurs arretes
  START,         // Demarrage
  RECOVER_WAIT,  // Attente avant le redressement
  RECOVER        // Balancement automatique
};

// Au demarrage, le robot reste en STOP, moteurs arretes
volatile MOTION_MODE motion_mode = STOP;

// Verrou de demarrage :
// true = le robot attend d'etre redresse manuellement ou par S2
// false = le robot a deja ete autorise a s'equilibrer
volatile bool startupLock = true;


// --------------------------------------------------
// PARAMETRES DE REDRESSEMENT
// --------------------------------------------------

// Temps d'attente apres appui sur S2
unsigned long recoveryStartTime = 0;

// Temps de la derniere inversion du balancier
unsigned long recoveryPhaseTime = 0;

const unsigned long recoveryWaitMs = 1500;
const unsigned long recoveryPhaseMs = 300;

// Vitesse utilisee pour le balancement
const int recoverySpeed = 25;

int recoveryDirection = 1;


// --------------------------------------------------
// MPU6050
// --------------------------------------------------

void mpuWrite(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}


// Initialisation du MPU6050
void mpuInit() {

  // Sortie du mode veille
  mpuWrite(0x6B, 0x01);

  // Configuration du gyroscope
  mpuWrite(0x1B, 0x00);

  // Configuration de l'accelerometre
  mpuWrite(0x1C, 0x00);
}


// Lecture des donnees brutes du MPU6050
bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14)
    return false;

  int16_t v[7];

  for (uint8_t i = 0; i < 7; ++i) {

    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();

    v[i] = (int16_t)((uint16_t)hi << 8 | lo);
  }

  ax = v[0];
  ay = v[1];
  az = v[2];

  gx = v[4];
  gy = v[5];
  gz = v[6];

  return true;
}


// --------------------------------------------------
// FILTRE DE KALMAN
// --------------------------------------------------

class KalmanFilter {

public:

  float Gyro_x, Gyro_z, angle = 0;

  void update(int16_t ax, int16_t ay, int16_t az,
              int16_t gx, int16_t gz);

private:

  float q_bias = 0;

  float P[2][2] = {
    {1, 0},
    {0, 1}
  };
};


// Mise a jour du filtre de Kalman
void KalmanFilter::update(int16_t ax, int16_t ay, int16_t az,
                          int16_t gx, int16_t gz) {

  const float dt = 0.005f;
  const float QA = 0.001f;
  const float QG = 0.005f;
  const float RA = 0.5f;

  // Angle mesure par l'accelerometre
  float measured = atan2((float)ay, (float)az) * 57.3f;

  // Vitesse angulaire du gyroscope
  Gyro_x = (gx - 128.1f) / 131.0f;

  // Prediction de l'angle
  float rate = Gyro_x - q_bias;

  angle += rate * dt;

  // Erreur entre accelerometre et gyroscope
  float error = measured - angle;

  // Prediction de la matrice de covariance
  float p00 = P[0][0] + (QA - P[0][1] - P[1][0]) * dt;
  float p01 = P[0][1] - P[1][1] * dt;
  float p10 = P[1][0] - P[1][1] * dt;
  float p11 = P[1][1] + QG * dt;

  // Calcul des gains de Kalman
  float k0 = p00 / (RA + p00);
  float k1 = p10 / (RA + p00);

  // Mise a jour de la covariance
  P[0][0] = p00 - k0 * p00;
  P[0][1] = p01 - k0 * p01;
  P[1][0] = p10 - k1 * p00;
  P[1][1] = p11 - k1 * p01;

  // Correction de l'angle
  angle += k0 * error;

  // Correction du biais gyroscopique
  q_bias += k1 * error;

  // Vitesse angulaire de rotation
  Gyro_z = -gz / 131.0f;
}


// Creation du filtre de Kalman
KalmanFilter kalman;

// Variables de mesure du MPU6050
int16_t ax, ay, az, gx, gy, gz;


// --------------------------------------------------
// ENCODEURS
// --------------------------------------------------

volatile unsigned long encL = 0;
volatile unsigned long encR = 0;

int encSpeedL = 0;
int encSpeedR = 0;

int speedPeriod = 0;


// --------------------------------------------------
// REGLAGES DES REGULATEURS
// --------------------------------------------------

// Regulateur d'equilibrage PD
double kp_balance = 55;
double kd_balance = 0.75;

// Regulateur de vitesse PI
double kp_speed = 10;
double ki_speed = 0.26;

// Regulateur de rotation
double kd_turn = 0.5;

// Valeurs de reference
double angle_zero = 0;
double angular_velocity_zero = 0;

// Sorties des regulateurs
double speedOutput = 0;
double turnOutput = 0;
double speedIntegral = 0;

// Filtrage de la vitesse
double speedFilter = 0;
double oldSpeedFilter = 0;

// Consignes de vitesse et de rotation
int targetSpeed = 0;
int targetTurn = 0;

// Commandes moteurs
double pwmL = 0;
double pwmR = 0;

// Angle mesure par le filtre de Kalman
float balanceAngle = 0;

// Plage de securite angulaire
const int8_t angleMin = -22;
const int8_t angleMax = 22;


// --------------------------------------------------
// ARRET DES MOTEURS
// --------------------------------------------------

void carStop() {

  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);

  digitalWrite(STBY_PIN, HIGH);

  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// --------------------------------------------------
// MESURE DU CAPTEUR ULTRASON
// --------------------------------------------------

// Le ZIP indique TRIG_PIN = 11 et ECHO_PIN = A3.
// La mesure est lancee periodiquement depuis loop(), jamais depuis l'ISR
// d'equilibrage.
void updateUltrasonic() {

  if (millis() - lastUltrasonicReadMs < ultrasonicPeriodMs)
    return;

  lastUltrasonicReadMs = millis();

  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  unsigned long echoTime =
      pulseIn(ULTRASONIC_ECHO_PIN, HIGH, ultrasonicTimeoutUs);

  bool previousObstacleState = obstacleDetected;

  if (echoTime == 0) {
    // Aucun echo : aucun obstacle detecte dans la plage mesuree.
    ultrasonicDistanceCm = 0.0f;
    obstacleDetected = false;
  } else {
    ultrasonicDistanceCm = echoTime * 0.01715f;

    if (ultrasonicDistanceCm <= obstacleStopDistance) {
      obstacleDetected = true;
    } else if (ultrasonicDistanceCm >= obstacleResumeDistance) {
      obstacleDetected = false;
    }
    
  }

  // Reinitialise l'integrale lors du changement d'etat pour eviter
  // qu'une ancienne consigne de vitesse ne soit conservee.
  if (obstacleDetected != previousObstacleState) {
    speedIntegral = 0;
  }
}


// --------------------------------------------------
// EQUILIBRAGE ET COMMANDE DES MOTEURS
// --------------------------------------------------

void balanceCar() {

  // Autorisation des interruptions pour la communication I2C
  sei();

  // Recuperation des valeurs des encodeurs
  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;

  encL = 0;
  encR = 0;

  // Lecture du MPU6050
  if (!mpuRead(ax, ay, az, gx, gy, gz)) {

    carStop();
    return;
  }

  // Mise a jour du filtre de Kalman
  kalman.update(ax, ay, az, gx, gz);

  balanceAngle = kalman.angle;


  // ------------------------------------------------
  // DETECTION DE LA POSITION DE DEPART
  // ------------------------------------------------
  //
  // Au demarrage, le robot est en position couchee.
  // Les moteurs restent arretes.
  //
  // Si le robot est redresse manuellement et reste
  // dans une plage de +/- 8 degres pendant 100 cycles,
  // l'equilibrage normal est automatiquement active.
  //
  // 100 cycles de 5 ms = environ 500 ms.
  //

  static uint8_t uprightTicks = 0;

  if (motion_mode == STOP && startupLock) {

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (uprightTicks < 100)
        ++uprightTicks;

      // Le robot est reste vertical suffisamment longtemps
      if (uprightTicks >= 100) {

        uprightTicks = 0;

        // Autorisation de l'equilibrage
        startupLock = false;

        // Reinitialisation des regulateurs
        speedIntegral = 0;

        speedFilter = 0;
        oldSpeedFilter = 0;

        speedOutput = 0;
        turnOutput = 0;

        targetSpeed = 0;
        targetTurn = 0;

        encSpeedL = 0;
        encSpeedR = 0;

        // Passage en equilibrage normal
        motion_mode = STANDBY;
      }

    } else {

      // Le robot est encore couche ou incline
      uprightTicks = 0;
    }

    // Tant que le robot n'est pas redresse,
    // les moteurs restent arretes.
    if (motion_mode == STOP) {
      carStop();
      return;
    }
  }


  // ------------------------------------------------
  // ATTENTE APRES APPUI SUR S2
  // ------------------------------------------------

  if (motion_mode == RECOVER_WAIT) {
    carStop();
    return;
  }


  // ------------------------------------------------
  // DETECTION DU RETOUR A LA VERTICALE
  // APRES UNE TENTATIVE DE REDRESSEMENT
  // ------------------------------------------------

  if (motion_mode == RECOVER ||
      (motion_mode == STOP && !startupLock)) {

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (uprightTicks < 100)
        ++uprightTicks;

      if (uprightTicks >= 100) {

        // Reinitialisation des regulateurs
        speedIntegral = 0;

        speedFilter = 0;
        oldSpeedFilter = 0;

        speedOutput = 0;
        turnOutput = 0;

        targetSpeed = 0;
        targetTurn = 0;

        encSpeedL = 0;
        encSpeedR = 0;

        uprightTicks = 0;

        // Retour a l'equilibrage normal
        motion_mode = STANDBY;
      }

    } else {

      uprightTicks = 0;
    }

  } else {

    uprightTicks = 0;
  }


  // ------------------------------------------------
  // REGULATEUR D'EQUILIBRAGE PD
  // ------------------------------------------------

  double balanceOutput =
      kp_balance * (balanceAngle - angle_zero)
    + kd_balance * (kalman.Gyro_x - angular_velocity_zero);


  // ------------------------------------------------
  // REGULATEUR DE VITESSE PI ET ROTATION
  // ------------------------------------------------

  if (++speedPeriod >= 8) {

    speedPeriod = 0;

    // Calcul de la vitesse moyenne
    double carSpeed = (encSpeedL + encSpeedR) * 0.5;

    encSpeedL = 0;
    encSpeedR = 0;

    // Filtrage de la vitesse
    speedFilter = oldSpeedFilter * 0.7 + carSpeed * 0.3;

    oldSpeedFilter = speedFilter;

    // Calcul de l'integrale de vitesse
    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000, 3000
    );

    // Sortie du regulateur de vitesse
    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;

    // Sortie du regulateur de rotation
    turnOutput = targetTurn + kd_turn * kalman.Gyro_z;
  }


  // ------------------------------------------------
  // CALCUL DES COMMANDES PWM
  // ------------------------------------------------

  pwmL = constrain(
    balanceOutput - speedOutput - turnOutput,
    -255, 255
  );

  pwmR = constrain(
    balanceOutput - speedOutput + turnOutput,
    -255, 255
  );


  // ------------------------------------------------
  // SECURITE EN CAS DE CHUTE
  // ------------------------------------------------

  if (motion_mode != START &&
      motion_mode != STOP &&
      motion_mode != RECOVER_WAIT &&
      motion_mode != RECOVER &&
      (balanceAngle < angleMin || balanceAngle > angleMax)) {

    motion_mode = STOP;

    carStop();
  }


  // ------------------------------------------------
  // MODE STOP
  // ------------------------------------------------

  if (motion_mode == STOP) {

    speedIntegral = 0;
    targetSpeed = 0;

    pwmL = 0;
    pwmR = 0;

    carStop();
    return;
  }


  // ------------------------------------------------
  // COMMANDE DES MOTEURS
  // ------------------------------------------------

  digitalWrite(AIN1, pwmL < 0);

  analogWrite(
    PWMA_LEFT,
    (int)(pwmL < 0 ? -pwmL : pwmL)
  );

  digitalWrite(BIN1, pwmR < 0);

  analogWrite(
    PWMB_RIGHT,
    (int)(pwmR < 0 ? -pwmR : pwmR)
  );
}


// --------------------------------------------------
// ENCODEUR GAUCHE
// --------------------------------------------------

void encoderLeft() {

  ++encL;
}


// --------------------------------------------------
// TIMER 2 : INTERRUPTION TOUTES LES 1 MS
// EQUILIBRAGE TOUTES LES 5 MS
// --------------------------------------------------

volatile uint8_t timerTicks = 0;

void setupBalanceTimer() {

  TCCR2A = 0;
  TCCR2B = _BV(CS22);

  TCNT2 = 6;

  TIMSK2 |= _BV(TOIE2);
}


// Interruption du Timer 2
ISR(TIMER2_OVF_vect) {

  TCNT2 = 6;

  if (++timerTicks >= 5) {

    timerTicks = 0;

    balanceCar();
  }
}


// --------------------------------------------------
// ENCODEUR DROIT
// --------------------------------------------------

ISR(PCINT2_vect) {

  static uint8_t previous = 0;

  uint8_t current = PIND & _BV(PD4);

  if (current != previous) {

    ++encR;

    previous = current;
  }
}


// --------------------------------------------------
// INITIALISATION
// --------------------------------------------------

void setup() {

  // Configuration des sorties moteur
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);

  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);

  pinMode(STBY_PIN, OUTPUT);

  // Configuration du bouton S2
  pinMode(S2_BUTTON_PIN, INPUT_PULLUP);

  // Configuration du capteur ultrason
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);


  // ----------------------------------------------
  // DEMARRAGE EN MODE COUCHE
  // ----------------------------------------------

  // Les moteurs sont arretes au lancement
  motion_mode = STOP;

  // La detection de redressement manuel est activee
  startupLock = true;

  carStop();


  // ----------------------------------------------
  // INITIALISATION DU MPU6050
  // ----------------------------------------------

  Wire.begin();

  mpuInit();


  // ----------------------------------------------
  // INITIALISATION DES ENCODEURS
  // ----------------------------------------------

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_A_PIN),
    encoderLeft,
    CHANGE
  );

  PCICR |= _BV(PCIE2);

  PCMSK2 |= _BV(PCINT20);


  // ----------------------------------------------
  // DEMARRAGE DU TIMER
  // ----------------------------------------------

  setupBalanceTimer();
}


// --------------------------------------------------
// BOUCLE PRINCIPALE
// --------------------------------------------------

void loop() {


  // ----------------------------------------------
  // DETECTION DU BOUTON S2 AVEC ANTI-REBOND
  // ----------------------------------------------

  static bool lastReading = HIGH;
  static bool stableState = HIGH;

  static unsigned long debounceTime = 0;

  bool reading = digitalRead(S2_BUTTON_PIN);

  if (reading != lastReading) {

    lastReading = reading;

    debounceTime = millis();
  }

  if (millis() - debounceTime >= 30 &&
      reading != stableState) {

    stableState = reading;


    // --------------------------------------------
    // APPUI SUR S2 LORSQUE LE ROBOT EST EN STOP
    // --------------------------------------------

    if (stableState == LOW && motion_mode == STOP) {

      // Autorisation de la detection de redressement
      // apres une tentative de recuperation
      startupLock = false;

      // Initialisation du temps de recuperation
      recoveryStartTime = millis();


      // Reinitialisation des regulateurs
      speedIntegral = 0;

      speedFilter = 0;
      oldSpeedFilter = 0;

      speedOutput = 0;
      turnOutput = 0;

      targetSpeed = 0;
      targetTurn = 0;

      encSpeedL = 0;
      encSpeedR = 0;


      // Passage en attente avant le balancement
      motion_mode = RECOVER_WAIT;

      carStop();
    }
  }


  // ----------------------------------------------
  // FIN DE L'ATTENTE DE 1,5 SECONDE
  // DEMARRAGE DU PREMIER BALANCEMENT
  // ----------------------------------------------

  if (motion_mode == RECOVER_WAIT &&
      millis() - recoveryStartTime >= recoveryWaitMs) {

    recoveryStartTime = millis();

    recoveryPhaseTime = millis();

    recoveryDirection = 1;

    speedIntegral = 0;

    targetSpeed = recoverySpeed;

    motion_mode = RECOVER;
  }


  // ----------------------------------------------
  // BALANCIER AUTOMATIQUE SANS LIMITE DE TENTATIVES
  // ----------------------------------------------

  if (motion_mode == RECOVER) {


    // --------------------------------------------
    // INVERSION DU SENS TOUTES LES 300 MS
    // --------------------------------------------

    if (millis() - recoveryPhaseTime >= recoveryPhaseMs) {

      recoveryPhaseTime = millis();

      recoveryDirection = -recoveryDirection;

      targetSpeed = recoveryDirection * recoverySpeed;

      speedIntegral = 0;
    }
  }


  // ------------------------------------------------
  // AVANCE AUTONOME ET DETECTION DES OBSTACLES
  // ------------------------------------------------

  updateUltrasonic();

  // Le robot avance uniquement en equilibrage normal.
  // Un obstacle met la consigne de translation a zero tout en
  // laissant le regulateur MPU6050 maintenir l'equilibre.
  if (motion_mode == STANDBY && !startupLock) {
    targetSpeed = obstacleDetected ? 0 : forwardSpeed;
    targetTurn = 0;  // trajectoire droite
  }
}
