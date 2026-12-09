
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
// FILTRE DE MAHONY (IMU 6 AXES : ACCELEROMETRE + GYROSCOPE)
// --------------------------------------------------

class MahonyFilter {
public:
  float Gyro_x = 0;  // deg/s, utilise par le regulateur PD
  float Gyro_z = 0;  // deg/s, utilise par le regulateur de rotation
  float angle = 0;   // angle de roulis en degres

  void update(int16_t axRaw, int16_t ayRaw, int16_t azRaw,
              int16_t gxRaw, int16_t gyRaw, int16_t gzRaw) {
    const float dt = 0.005f;       // Periode nominale : 5 ms
    const float twoKp = 2.0f;      // Gain proportionnel Mahony
    const float twoKi = 0.0f;      // Integral desactive au depart

    // Gyroscope en degres/s, puis conversion en radians/s
    Gyro_x = (gxRaw - 128.1f) / 131.0f;
    Gyro_z = -gzRaw / 131.0f;

    float gx = Gyro_x * 0.01745329252f;
    float gy = (gyRaw / 131.0f) * 0.01745329252f;
    float gz = (gzRaw / 131.0f) * 0.01745329252f;

    // Accelerometre : normalisation du vecteur mesure
    float ax = (float)axRaw;
    float ay = (float)ayRaw;
    float az = (float)azRaw;
    float norm = sqrt(ax * ax + ay * ay + az * az);

    if (norm > 0.000001f) {
      ax /= norm;
      ay /= norm;
      az /= norm;

      // Initialisation de l'orientation a partir de la premiere mesure.
      // Le robot utilise l'angle de roulis atan2(ay, az).
      if (!initialized) {
        float initialRoll = atan2(ay, az);
        q0 = cos(0.5f * initialRoll);
        q1 = sin(0.5f * initialRoll);
        q2 = 0.0f;
        q3 = 0.0f;
        angle = initialRoll * 57.29578f;
        initialized = true;
        return;
      }

      // Estimation de la direction de la gravite depuis le quaternion
      float vx = 2.0f * (q1 * q3 - q0 * q2);
      float vy = 2.0f * (q0 * q1 + q2 * q3);
      float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

      // Produit vectoriel entre gravite estimee et mesuree
      float ex = ay * vz - az * vy;
      float ey = az * vx - ax * vz;
      float ez = ax * vy - ay * vx;

      // Correction integrale facultative du biais gyroscopique
      if (twoKi > 0.0f) {
        integralFBx += twoKi * ex * dt;
        integralFBy += twoKi * ey * dt;
        integralFBz += twoKi * ez * dt;
      } else {
        integralFBx = 0.0f;
        integralFBy = 0.0f;
        integralFBz = 0.0f;
      }

      gx += twoKp * ex + integralFBx;
      gy += twoKp * ey + integralFBy;
      gz += twoKp * ez + integralFBz;
    }

    // Integration du quaternion
    float halfDt = 0.5f * dt;
    float qa = q0;
    float qb = q1;
    float qc = q2;

    q0 += (-qb * gx - qc * gy - q3 * gz) * halfDt;
    q1 += ( qa * gx + qc * gz - q3 * gy) * halfDt;
    q2 += ( qa * gy - qb * gz + q3 * gx) * halfDt;
    q3 += ( qa * gz + qb * gy - qc * gx) * halfDt;

    // Normalisation du quaternion
    float qNorm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (qNorm > 0.000001f) {
      q0 /= qNorm;
      q1 /= qNorm;
      q2 /= qNorm;
      q3 /= qNorm;
    }

    // Extraction de l'angle de roulis, coherent avec atan2(ay, az)
    angle = atan2(2.0f * (q0*q1 + q2*q3),
                  1.0f - 2.0f * (q1*q1 + q2*q2)) * 57.29578f;
  }

private:
  // Quaternion d'orientation : q0 = partie scalaire
  float q0 = 1.0f;
  float q1 = 0.0f;
  float q2 = 0.0f;
  float q3 = 0.0f;

  bool initialized = false;

  // Termes integrals de correction
  float integralFBx = 0.0f;
  float integralFBy = 0.0f;
  float integralFBz = 0.0f;
};

// Creation du filtre de Mahony
MahonyFilter attitudeFilter;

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

// Angle mesure par le filtre de Mahony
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

  // Mise a jour du filtre de Mahony
  attitudeFilter.update(ax, ay, az, gx, gy, gz);

  balanceAngle = attitudeFilter.angle;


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
    + kd_balance * (attitudeFilter.Gyro_x - angular_velocity_zero);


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
    turnOutput = targetTurn + kd_turn * attitudeFilter.Gyro_z;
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
}