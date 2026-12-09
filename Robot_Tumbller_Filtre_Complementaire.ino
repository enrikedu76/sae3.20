
// ==========================================================
// TUMBLLER - JALON 2
// Equilibrage autonome + redressement automatique par S2
// Arduino Uno / ATmega328P - MPU6050
// Filtre complementaire - Regulateurs PD / PI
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
  RECOVER,
  TRANSITION
};

volatile MOTION_MODE motion_mode = STOP;

volatile bool startupLock = true;
volatile bool recoveryNeedsButton = false;

// ----------------------------------------------------------
// PARAMETRES DE REDRESSEMENT - JALON 2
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

// Compteurs de stabilisation
volatile uint8_t uprightTicks = 0;
volatile uint8_t transitionTicks = 0;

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

  mpuWrite(0x6B, 0x01);
  mpuWrite(0x1B, 0x00);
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
// FILTRE COMPLEMENTAIRE
// ----------------------------------------------------------

class ComplementaryFilter {

public:

  float Gyro_x = 0;
  float Gyro_z = 0;
  float angle = 0;

  void update(int16_t ax, int16_t ay, int16_t az,
              int16_t gx, int16_t gz) {

    const float dt = 0.005f;
    const float alpha = 0.98f;

    // Angle accelerometrique
    float measured =
      atan2((float)ay, (float)az) * 57.29578f;

    // Vitesses gyroscopiques
    Gyro_x = (gx - 128.1f) / 131.0f;
    Gyro_z = -gz / 131.0f;

    // Initialisation
    static bool initialized = false;

    if (!initialized) {

      angle = measured;
      initialized = true;
      return;
    }

    // Prediction gyroscope + correction accelerometre
    angle =
      alpha * (angle + Gyro_x * dt)
      + (1.0f - alpha) * measured;
  }
};

ComplementaryFilter attitudeFilter;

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
// REGULATEURS
// ----------------------------------------------------------

double kp_balance = 55;
double kd_balance = 0.75;

double kp_speed = 10;
double ki_speed = 0.26;

double kd_turn = 0.5;

double angle_zero = 0;
double angular_velocity_zero = 0;

double speedOutput = 0;
double turnOutput = 0;
double speedIntegral = 0;

double speedFilter = 0;
double oldSpeedFilter = 0;

int targetSpeed = 0;
int targetTurn = 0;

double pwmL = 0;
double pwmR = 0;

volatile float balanceAngle = 0;

const int8_t angleMin = -22;
const int8_t angleMax = 22;

// ----------------------------------------------------------
// LECTURE SECURISEE DE L'ANGLE
// ----------------------------------------------------------

float getBalanceAngle() {

  float angleCopy;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    angleCopy = balanceAngle;
  }

  return angleCopy;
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

  speedPeriod = 0;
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
// ARRET APRES ECHEC DU REDRESSEMENT
// ----------------------------------------------------------

void stopRecovery() {

  targetSpeed = 0;
  targetTurn = 0;

  speedIntegral = 0;

  recoveryNeedsButton = true;

  motion_mode = STOP;

  uprightTicks = 0;
  transitionTicks = 0;

  carStop();
}

// ----------------------------------------------------------
// EQUILIBRAGE ET COMMANDE DES MOTEURS
// ----------------------------------------------------------

void balanceCar() {

  // Attention : cette architecture conserve la lecture I2C
  // dans l'interruption Timer2 du programme initial.
  sei();

  // Lecture encodeurs
  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;

  encL = 0;
  encR = 0;

  // Lecture MPU6050
  if (!mpuRead(ax, ay, az, gx, gy, gz)) {

    carStop();
    return;
  }

  // Mise a jour filtre complementaire
  attitudeFilter.update(ax, ay, az, gx, gz);

  balanceAngle = attitudeFilter.angle;

  // --------------------------------------------------------
  // DETECTION DU REDRESSEMENT MANUEL AU DEMARRAGE
  // --------------------------------------------------------

  if (motion_mode == STOP &&
      startupLock &&
      !recoveryNeedsButton) {

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (uprightTicks < 100)
        uprightTicks++;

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

    carStop();
    return;
  }

  // --------------------------------------------------------
  // DETECTION DU RETOUR A LA VERTICALE
  // --------------------------------------------------------

  if (motion_mode == RECOVER) {

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (uprightTicks < 100)
        uprightTicks++;

      // Verticalite maintenue pendant environ 500 ms
      if (uprightTicks >= 100) {

        uprightTicks = 0;
        transitionTicks = 0;

        // Passage a la phase de transition
        targetSpeed = 0;
        speedIntegral = 0;

        motion_mode = TRANSITION;
      }

    } else {

      uprightTicks = 0;
    }
  }

  // --------------------------------------------------------
  // PHASE DE TRANSITION VERS L'EQUILIBRE
  // --------------------------------------------------------

  if (motion_mode == TRANSITION) {

    targetSpeed = 0;

    if (balanceAngle >= -8 && balanceAngle <= 8) {

      if (transitionTicks < 100)
        transitionTicks++;

      // Stabilite confirmee pendant environ 500 ms
      if (transitionTicks >= 100) {

        transitionTicks = 0;
        uprightTicks = 0;

        resetControllers();

        recoveryNeedsButton = false;
        startupLock = false;

        motion_mode = STANDBY;
      }

    } else {

      transitionTicks = 0;
    }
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

    speedFilter =
      oldSpeedFilter * 0.7 + carSpeed * 0.3;

    oldSpeedFilter = speedFilter;

    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000, 3000
    );

    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;

    turnOutput =
      targetTurn + kd_turn * attitudeFilter.Gyro_z;
  }

  // --------------------------------------------------------
  // CALCUL PWM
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
      motion_mode != TRANSITION &&
      (balanceAngle < angleMin ||
       balanceAngle > angleMax)) {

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
// TIMER 2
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
// INITIALISATION
// ----------------------------------------------------------

void setup() {

  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);

  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);

  pinMode(STBY_PIN, OUTPUT);

  pinMode(S2_BUTTON_PIN, INPUT_PULLUP);

  motion_mode = STOP;

  startupLock = true;
  recoveryNeedsButton = false;

  carStop();

  Wire.begin();

  mpuInit();

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_A_PIN),
    encoderLeft,
    CHANGE
  );

  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);

  setupBalanceTimer();
}

// ----------------------------------------------------------
// BOUCLE PRINCIPALE
// ----------------------------------------------------------

void loop() {

  // --------------------------------------------------------
  // BOUTON S2 AVEC ANTI-REBOND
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

    if (stableState == LOW &&
        motion_mode == STOP) {

      startupLock = false;
      recoveryNeedsButton = false;

      recoveryStartTime = millis();

      // Les 15 secondes comprennent les 1,5 secondes d'attente
      recoveryTotalStartTime = recoveryStartTime;

      recoveryAttemptCount = 0;
      recoveryHalfCycles = 0;

      recoveryDirection = 1;

      uprightTicks = 0;
      transitionTicks = 0;

      resetControllers();

      motion_mode = RECOVER_WAIT;

      carStop();
    }
  }

  // --------------------------------------------------------
  // ATTENTE DE 1,5 SECONDE
  // --------------------------------------------------------

  if (motion_mode == RECOVER_WAIT) {

    unsigned long now = millis();

    // Limite totale de 15 secondes
    if (now - recoveryTotalStartTime >=
        recoveryMaxDurationMs) {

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
  // BALANCEMENT AUTOMATIQUE
  // --------------------------------------------------------

  if (motion_mode == RECOVER) {

    unsigned long now = millis();

    float currentAngle = getBalanceAngle();

    // Limite globale de 15 secondes
    if (now - recoveryTotalStartTime >=
        recoveryMaxDurationMs) {

      stopRecovery();
      return;
    }

    bool reverseRequested = false;

    // Inversion selon l'angle mesure
    if (recoveryDirection > 0 &&
        currentAngle >= recoveryAngleThreshold) {

      reverseRequested = true;
    }

    else if (recoveryDirection < 0 &&
             currentAngle <= -recoveryAngleThreshold) {

      reverseRequested = true;
    }

    // Inversion de secours si le seuil n'est pas atteint
    if (!reverseRequested &&
        now - recoveryPhaseTime >=
        recoveryPhaseTimeoutMs) {

      reverseRequested = true;
    }

    // Inversion du sens
    if (reverseRequested) {

      recoveryDirection = -recoveryDirection;

      recoveryPhaseTime = now;

      recoveryHalfCycles++;

      targetSpeed =
        recoveryDirection * recoverySpeed;

      speedIntegral = 0;

      // Deux inversions = une tentative complete
      if (recoveryHalfCycles % 2 == 0) {

        recoveryAttemptCount++;
      }

      // Maximum trois tentatives
      if (recoveryAttemptCount >=
          recoveryMaxAttempts) {

        stopRecovery();
        return;
      }
    }
  }

  // --------------------------------------------------------
  // SECURITE : LIMITE DE TEMPS EN TRANSITION
  // --------------------------------------------------------

  if (motion_mode == TRANSITION) {

    unsigned long now = millis();

    if (now - recoveryTotalStartTime >=
        recoveryMaxDurationMs) {

      stopRecovery();
      return;
    }
  }
}
