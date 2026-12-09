
// ==========================================================
// TUMBLLER : EQUILIBRAGE AUTONOME + REDRESSEMENT AUTOMATIQUE
// Arduino Uno / ATmega328P - MPU6050 - Driver moteur double
// Filtre Mahony 6 axes
// ==========================================================

#include <Arduino.h>
#include <Wire.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

// ----------------------------------------------------------
// BROCHES
// ----------------------------------------------------------

#define AIN1 7
#define PWMA_LEFT 5
#define BIN1 12
#define PWMB_RIGHT 6
#define STBY_PIN 8
#define ENCODER_LEFT_A_PIN 2
#define S2_BUTTON_PIN 10
#define MPU_ADDR 0x68

// ----------------------------------------------------------
// MODES DE FONCTIONNEMENT
// ----------------------------------------------------------

enum MOTION_MODE {
  STANDBY,
  STOP,
  START,
  RECOVER_WAIT,
  RECOVER
};

volatile MOTION_MODE motion_mode = STOP;
volatile bool startupLock = true;

// Verrou empêchant le redémarrage automatique après un échec
volatile bool recoveryNeedsButton = false;

// ----------------------------------------------------------
// PARAMETRES DE REDRESSEMENT
// ----------------------------------------------------------

unsigned long recoveryStartTime = 0;
unsigned long recoveryTotalStartTime = 0;
unsigned long recoveryPhaseTime = 0;

const unsigned long recoveryWaitMs = 1500;
const unsigned long recoveryPhaseTimeoutMs = 1200;
const unsigned long recoveryMaxDurationMs = 15000;

const uint8_t recoveryMaxAttempts = 3;

const float recoveryAngleThreshold = 35.0f;

const int recoverySpeed = 25;

int recoveryDirection = 1;

uint8_t recoveryHalfCycles = 0;
uint8_t recoveryAttemptCount = 0;

// ----------------------------------------------------------
// MPU6050
// ----------------------------------------------------------

void mpuWrite(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void mpuInit() {

  // Sortie du mode veille
  mpuWrite(0x6B, 0x01);

  // Gyroscope : +/- 250 deg/s
  mpuWrite(0x1B, 0x00);

  // Accelerometre : +/- 2g
  mpuWrite(0x1C, 0x00);
}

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

// ----------------------------------------------------------
// FILTRE DE MAHONY
// ----------------------------------------------------------

class MahonyFilter {

public:

  float Gyro_x = 0;
  float Gyro_z = 0;
  float angle = 0;

  void update(int16_t axRaw, int16_t ayRaw, int16_t azRaw,
              int16_t gxRaw, int16_t gyRaw, int16_t gzRaw) {

    const float dt = 0.005f;
    const float twoKp = 2.0f;
    const float twoKi = 0.0f;

    // Gyroscope en degres/s
    Gyro_x = (gxRaw - 128.1f) / 131.0f;
    Gyro_z = -gzRaw / 131.0f;

    // Conversion en radians/s
    float gx = Gyro_x * 0.01745329252f;
    float gy = (gyRaw / 131.0f) * 0.01745329252f;
    float gz = (gzRaw / 131.0f) * 0.01745329252f;

    // Accelerometre
    float ax = (float)axRaw;
    float ay = (float)ayRaw;
    float az = (float)azRaw;

    float norm = sqrt(ax * ax + ay * ay + az * az);

    if (norm > 0.000001f) {

      ax /= norm;
      ay /= norm;
      az /= norm;

      // Initialisation du quaternion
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

      // Gravite estimee
      float vx = 2.0f * (q1 * q3 - q0 * q2);
      float vy = 2.0f * (q0 * q1 + q2 * q3);
      float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

      // Erreur de mesure
      float ex = ay * vz - az * vy;
      float ey = az * vx - ax * vz;
      float ez = ax * vy - ay * vx;

      // Correction integrale
      if (twoKi > 0.0f) {

        integralFBx += twoKi * ex * dt;
        integralFBy += twoKi * ey * dt;
        integralFBz += twoKi * ez * dt;

      } else {

        integralFBx = 0.0f;
        integralFBy = 0.0f;
        integralFBz = 0.0f;
      }

      // Correction proportionnelle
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

    // Normalisation
    float qNorm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);

    if (qNorm > 0.000001f) {

      q0 /= qNorm;
      q1 /= qNorm;
      q2 /= qNorm;
      q3 /= qNorm;
    }

    // Extraction de l'angle de roulis
    angle = atan2(
      2.0f * (q0*q1 + q2*q3),
      1.0f - 2.0f * (q1*q1 + q2*q2)
    ) * 57.29578f;
  }

private:

  float q0 = 1.0f;
  float q1 = 0.0f;
  float q2 = 0.0f;
  float q3 = 0.0f;

  bool initialized = false;

  float integralFBx = 0.0f;
  float integralFBy = 0.0f;
  float integralFBz = 0.0f;
};

MahonyFilter attitudeFilter;

// Variables MPU
int16_t ax, ay, az, gx, gy, gz;

// ----------------------------------------------------------
// ENCODEURS
// ----------------------------------------------------------

volatile unsigned long encL = 0;
volatile unsigned long encR = 0;

int encSpeedL = 0;
int encSpeedR = 0;

int speedPeriod = 0;

// ----------------------------------------------------------
// REGLAGES DES REGULATEURS
// ----------------------------------------------------------

// Regulateur d'equilibrage PD
double kp_balance = 55;
double kd_balance = 0.75;

// Regulateur de vitesse PI
double kp_speed = 10;
double ki_speed = 0.26;

// Regulateur de rotation
double kd_turn = 0.5;

// References
double angle_zero = 0;
double angular_velocity_zero = 0;

// Sorties
double speedOutput = 0;
double turnOutput = 0;
double speedIntegral = 0;

// Filtrage vitesse
double speedFilter = 0;
double oldSpeedFilter = 0;

// Consignes
int targetSpeed = 0;
int targetTurn = 0;

// Commandes moteurs
double pwmL = 0;
double pwmR = 0;

// Angle mesure par Mahony
volatile float balanceAngle = 0;

// Limites de securite
const int8_t angleMin = -22;
const int8_t angleMax = 22;

// ----------------------------------------------------------
// LECTURE SECURISEE DE L'ANGLE
// ----------------------------------------------------------

float getBalanceAngle() {

  float angleSnapshot;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    angleSnapshot = balanceAngle;
  }

  return angleSnapshot;
}

// ----------------------------------------------------------
// REINITIALISATION DES REGULATEURS
// ----------------------------------------------------------

void resetControllers() {

  speedIntegral = 0;

  speedFilter = 0;
  oldSpeedFilter = 0;

  speedOutput = 0;
  turnOutput = 0;

  targetSpeed = 0;
  targetTurn = 0;

  encSpeedL = 0;
  encSpeedR = 0;
}

// ----------------------------------------------------------
// ARRET DES MOTEURS
// ----------------------------------------------------------

void carStop() {

  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);

  digitalWrite(STBY_PIN, HIGH);

  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// ----------------------------------------------------------
// EQUILIBRAGE ET COMMANDE DES MOTEURS
// ----------------------------------------------------------

void balanceCar() {

  // Autorisation des interruptions pour Wire
  sei();

  // Recuperation des encodeurs
  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;

  encL = 0;
  encR = 0;

  // Lecture MPU6050
  if (!mpuRead(ax, ay, az, gx, gy, gz)) {

    carStop();
    return;
  }

  // Mise a jour Mahony
  attitudeFilter.update(ax, ay, az, gx, gy, gz);

  balanceAngle = attitudeFilter.angle;

  // --------------------------------------------------------
  // DETECTION DU REDRESSEMENT MANUEL AU DEMARRAGE
  // --------------------------------------------------------

  static uint8_t uprightTicks = 0;

  if (motion_mode == STOP &&
      startupLock &&
      !recoveryNeedsButton) {

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (uprightTicks < 100)
        ++uprightTicks;

      if (uprightTicks >= 100) {

        uprightTicks = 0;

        startupLock = false;

        resetControllers();

        motion_mode = STANDBY;
      }

    } else {

      uprightTicks = 0;
    }

    if (motion_mode == STOP) {

      carStop();
      return;
    }
  }

  // --------------------------------------------------------
  // ATTENTE AVANT REDRESSEMENT
  // --------------------------------------------------------

  if (motion_mode == RECOVER_WAIT) {

    uprightTicks = 0;

    carStop();
    return;
  }

  // --------------------------------------------------------
  // DETECTION DU RETOUR A LA VERTICALE
  // --------------------------------------------------------

  if (motion_mode == RECOVER ||
      (motion_mode == STOP &&
       !startupLock &&
       !recoveryNeedsButton)) {

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (uprightTicks < 100)
        ++uprightTicks;

      if (uprightTicks >= 100) {

        uprightTicks = 0;

        resetControllers();

        // Redressement reussi
        recoveryNeedsButton = false;

        motion_mode = STANDBY;
      }

    } else {

      uprightTicks = 0;
    }

  } else {

    uprightTicks = 0;
  }

  // --------------------------------------------------------
  // REGULATEUR D'EQUILIBRAGE PD
  // --------------------------------------------------------

  double balanceOutput =
      kp_balance * (balanceAngle - angle_zero)
    + kd_balance * (attitudeFilter.Gyro_x - angular_velocity_zero);

  // --------------------------------------------------------
  // REGULATEUR DE VITESSE PI ET ROTATION
  // --------------------------------------------------------

  if (++speedPeriod >= 8) {

    speedPeriod = 0;

    double carSpeed = (encSpeedL + encSpeedR) * 0.5;

    encSpeedL = 0;
    encSpeedR = 0;

    speedFilter = oldSpeedFilter * 0.7 + carSpeed * 0.3;

    oldSpeedFilter = speedFilter;

    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000, 3000
    );

    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;

    turnOutput = targetTurn + kd_turn * attitudeFilter.Gyro_z;
  }

  // --------------------------------------------------------
  // CALCUL DES COMMANDES PWM
  // --------------------------------------------------------

  pwmL = constrain(
    balanceOutput - speedOutput - turnOutput,
    -255, 255
  );

  pwmR = constrain(
    balanceOutput - speedOutput + turnOutput,
    -255, 255
  );

  // --------------------------------------------------------
  // SECURITE EN CAS DE CHUTE
  // --------------------------------------------------------

  if (motion_mode != START &&
      motion_mode != STOP &&
      motion_mode != RECOVER_WAIT &&
      motion_mode != RECOVER &&
      (balanceAngle < angleMin || balanceAngle > angleMax)) {

    motion_mode = STOP;

    carStop();
    return;
  }

  // --------------------------------------------------------
  // MODE STOP
  // --------------------------------------------------------

  if (motion_mode == STOP) {

    speedIntegral = 0;
    targetSpeed = 0;

    pwmL = 0;
    pwmR = 0;

    carStop();
    return;
  }

  // --------------------------------------------------------
  // COMMANDE DES MOTEURS
  // --------------------------------------------------------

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

// ----------------------------------------------------------
// ENCODEUR GAUCHE
// ----------------------------------------------------------

void encoderLeft() {

  ++encL;
}

// ----------------------------------------------------------
// TIMER 2 : INTERRUPTION TOUTES LES 1 MS
// EQUILIBRAGE TOUTES LES 5 MS
// ----------------------------------------------------------

volatile uint8_t timerTicks = 0;

void setupBalanceTimer() {

  TCCR2A = 0;
  TCCR2B = _BV(CS22);

  TCNT2 = 6;

  TIMSK2 |= _BV(TOIE2);
}

ISR(TIMER2_OVF_vect) {

  TCNT2 = 6;

  if (++timerTicks >= 5) {

    timerTicks = 0;

    balanceCar();
  }
}

// ----------------------------------------------------------
// ENCODEUR DROIT
// ----------------------------------------------------------

ISR(PCINT2_vect) {

  static uint8_t previous = 0;

  uint8_t current = PIND & _BV(PD4);

  if (current != previous) {

    ++encR;

    previous = current;
  }
}

// ----------------------------------------------------------
// ECHEC DU REDRESSEMENT
// ----------------------------------------------------------

void stopRecovery() {

  targetSpeed = 0;
  targetTurn = 0;

  speedIntegral = 0;

  recoveryNeedsButton = true;

  // Le robot attend un nouvel appui sur S2
  motion_mode = STOP;

  carStop();
}

// ----------------------------------------------------------
// INITIALISATION
// ----------------------------------------------------------

void setup() {

  // Sorties moteurs
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);

  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);

  pinMode(STBY_PIN, OUTPUT);

  // Bouton S2
  pinMode(S2_BUTTON_PIN, INPUT_PULLUP);

  // Demarrage en STOP
  motion_mode = STOP;

  startupLock = true;
  recoveryNeedsButton = false;

  carStop();

  // MPU6050
  Wire.begin();

  mpuInit();

  // Encodeur gauche
  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_A_PIN),
    encoderLeft,
    CHANGE
  );

  // Encodeur droit
  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);

  // Timer d'equilibrage
  setupBalanceTimer();
}

// ----------------------------------------------------------
// BOUCLE PRINCIPALE
// ----------------------------------------------------------

void loop() {

  // --------------------------------------------------------
  // DETECTION DU BOUTON S2 AVEC ANTI-REBOND
  // --------------------------------------------------------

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

    // ------------------------------------------------------
    // APPUI SUR S2 EN MODE STOP
    // ------------------------------------------------------

    if (stableState == LOW && motion_mode == STOP) {

      startupLock = false;

      recoveryNeedsButton = false;

      recoveryStartTime = millis();

      // Le delai d'attente est inclus dans les 15 secondes
      recoveryTotalStartTime = recoveryStartTime;

      recoveryAttemptCount = 0;
      recoveryHalfCycles = 0;

      recoveryDirection = 1;

      resetControllers();

      motion_mode = RECOVER_WAIT;

      carStop();
    }
  }

  // --------------------------------------------------------
  // ATTENTE DE 1,5 SECONDE AVANT LE BALANCEMENT
  // --------------------------------------------------------

  if (motion_mode == RECOVER_WAIT) {

    unsigned long now = millis();

    // Limite totale de 15 secondes
    if (now - recoveryTotalStartTime >= recoveryMaxDurationMs) {

      stopRecovery();
      return;
    }

    if (now - recoveryStartTime >= recoveryWaitMs) {

      recoveryPhaseTime = now;

      recoveryDirection = 1;

      recoveryHalfCycles = 0;
      recoveryAttemptCount = 0;

      speedIntegral = 0;

      targetSpeed = recoveryDirection * recoverySpeed;

      motion_mode = RECOVER;
    }
  }

  // --------------------------------------------------------
  // BALANCIER AUTOMATIQUE SYNCHRONISE AVEC L'ANGLE
  // --------------------------------------------------------

  if (motion_mode == RECOVER) {

    unsigned long now = millis();

    float currentAngle = getBalanceAngle();

    // ------------------------------------------------------
    // LIMITE TOTALE DE 15 SECONDES
    // ------------------------------------------------------

    if (now - recoveryTotalStartTime >= recoveryMaxDurationMs) {

      stopRecovery();
      return;
    }

    bool reverseRequested = false;

    // ------------------------------------------------------
    // INVERSION SELON L'INCLINAISON
    // ------------------------------------------------------

    if (recoveryDirection > 0 &&
        currentAngle >= recoveryAngleThreshold) {

      reverseRequested = true;
    }

    else if (recoveryDirection < 0 &&
             currentAngle <= -recoveryAngleThreshold) {

      reverseRequested = true;
    }

    // ------------------------------------------------------
    // SECURITE TEMPORELLE
    // ------------------------------------------------------

    if (!reverseRequested &&
        now - recoveryPhaseTime >= recoveryPhaseTimeoutMs) {

      reverseRequested = true;
    }

    // ------------------------------------------------------
    // INVERSION DU SENS
    // ------------------------------------------------------

    if (reverseRequested) {

      recoveryDirection = -recoveryDirection;

      recoveryPhaseTime = now;

      recoveryHalfCycles++;

      targetSpeed = recoveryDirection * recoverySpeed;

      speedIntegral = 0;

      // Deux inversions constituent une tentative complete
      if (recoveryHalfCycles % 2 == 0) {

        recoveryAttemptCount++;
      }

      // ----------------------------------------------------
      // LIMITE DE TROIS TENTATIVES
      // ----------------------------------------------------

      if (recoveryAttemptCount >= recoveryMaxAttempts) {

        stopRecovery();
        return;
      }
    }
  }
}
