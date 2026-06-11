#include <Arduino.h>
#include <Ps3Controller.h>
#include <math.h>

// Sixaxis Pair Tool "Current Master" for the PS3 controller.
constexpr const char* PS3_MASTER_MAC = "8c:7c:b5:fc:3b:39";

// TB6612FNG pins from the schematic.
constexpr uint8_t PIN_PWMA = 32;  // Motor A PWM
constexpr uint8_t PIN_AIN1 = 25;
constexpr uint8_t PIN_AIN2 = 33;
constexpr uint8_t PIN_PWMB = 12;  // Motor B PWM
constexpr uint8_t PIN_BIN1 = 27;
constexpr uint8_t PIN_BIN2 = 14;
constexpr uint8_t PIN_STBY = 26;

// Motor assignment. Change these two if the real robot is wired opposite.
constexpr bool MOTOR_A_IS_LEFT = true;
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// ESP32 LEDC PWM.
constexpr uint8_t PWM_CHANNEL_A = 0;
constexpr uint8_t PWM_CHANNEL_B = 1;
constexpr uint32_t PWM_FREQ_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;

// Drive mode tuning.
constexpr int MAX_PWM_NORMAL = 190;
constexpr int MAX_PWM_ATTACK = 255;
constexpr int MAX_PWM_PRECISION = 110;

constexpr int REVERSE_MAX_PWM_NORMAL = 140;
constexpr int REVERSE_MAX_PWM_ATTACK = 170;
constexpr int REVERSE_MAX_PWM_PRECISION = 80;
constexpr int REVERSE_RAMP_UP = 10;
constexpr int REVERSE_RAMP_DOWN = 20;

constexpr float STEERING_GAIN_NORMAL = 0.85f;
constexpr float STEERING_GAIN_ATTACK = 0.65f;
constexpr float STEERING_GAIN_PRECISION = 0.70f;

constexpr int RAMP_UP_NORMAL = 15;
constexpr int RAMP_DOWN_NORMAL = 30;
constexpr int RAMP_UP_ATTACK = 22;
constexpr int RAMP_DOWN_ATTACK = 35;
constexpr int RAMP_UP_PRECISION = 8;
constexpr int RAMP_DOWN_PRECISION = 18;

constexpr int SPIN_PWM_PRECISION = 90;
constexpr int SPIN_PWM_NORMAL = 150;
constexpr int SPIN_PWM_ATTACK = 220;

// Safety and input tuning.
constexpr uint8_t STICK_DEADZONE = 12;
constexpr uint8_t TRIGGER_DEADZONE = 8;
constexpr float EXPO_STEERING = 0.35f;
constexpr float EXPO_THROTTLE = 0.20f;

constexpr int BRAKE_MIN = 40;
constexpr int BRAKE_MAX = 255;
constexpr int SOFT_BRAKE_ON_THROTTLE_RELEASE = 60;
constexpr int EMERGENCY_BRAKE_POWER = 255;
constexpr uint32_t EMERGENCY_BRAKE_TIME_MS = 200;

constexpr uint32_t REVERSE_BRAKE_TIME_MS = 55;
constexpr int REVERSE_ENTRY_THRESHOLD = 35;
constexpr uint32_t FAILSAFE_TIMEOUT_MS = 200;

constexpr float LEFT_MOTOR_TRIM = 1.00f;
constexpr float RIGHT_MOTOR_TRIM = 1.00f;
constexpr int MIN_EFFECTIVE_PWM = 45;

constexpr uint32_t DEBUG_INTERVAL_MS = 250;

enum class RobotState {
  DISARMED,
  ARMED,
  EMERGENCY_STOP,
  FAILSAFE,
};

enum class DriveMode {
  NORMAL,
  ATTACK,
  PRECISION,
};

struct ModeParams {
  int maxForwardPwm;
  int maxReversePwm;
  float steeringGain;
  int rampUp;
  int rampDown;
  int spinPwm;
};

struct DriveCommand {
  int leftTarget = 0;
  int rightTarget = 0;
  bool brake = false;
  int brakePower = 0;
};

RobotState state = RobotState::DISARMED;
DriveMode driveMode = DriveMode::NORMAL;

volatile uint32_t lastDataMs = 0;
uint32_t lastDebugMs = 0;
uint32_t directionBrakeUntilMs = 0;
bool lastConnected = false;

int actualLeftPwm = 0;
int actualRightPwm = 0;
int targetLeftPwm = 0;
int targetRightPwm = 0;

const char* stateName(RobotState value) {
  switch (value) {
    case RobotState::DISARMED:
      return "DISARMED";
    case RobotState::ARMED:
      return "ARMED";
    case RobotState::EMERGENCY_STOP:
      return "EMERGENCY_STOP";
    case RobotState::FAILSAFE:
      return "FAILSAFE";
  }
  return "UNKNOWN";
}

const char* modeName(DriveMode value) {
  switch (value) {
    case DriveMode::NORMAL:
      return "NORMAL";
    case DriveMode::ATTACK:
      return "ATTACK";
    case DriveMode::PRECISION:
      return "PRECISION";
  }
  return "UNKNOWN";
}

ModeParams currentModeParams() {
  switch (driveMode) {
    case DriveMode::ATTACK:
      return {MAX_PWM_ATTACK, REVERSE_MAX_PWM_ATTACK, STEERING_GAIN_ATTACK,
              RAMP_UP_ATTACK, RAMP_DOWN_ATTACK, SPIN_PWM_ATTACK};
    case DriveMode::PRECISION:
      return {MAX_PWM_PRECISION, REVERSE_MAX_PWM_PRECISION,
              STEERING_GAIN_PRECISION, RAMP_UP_PRECISION, RAMP_DOWN_PRECISION,
              SPIN_PWM_PRECISION};
    case DriveMode::NORMAL:
    default:
      return {MAX_PWM_NORMAL, REVERSE_MAX_PWM_NORMAL, STEERING_GAIN_NORMAL,
              RAMP_UP_NORMAL, RAMP_DOWN_NORMAL, SPIN_PWM_NORMAL};
  }
}

void setState(RobotState next) {
  if (state == next) return;
  state = next;
  Serial.printf("STATE: %s\n", stateName(state));
}

void setDriveMode(DriveMode next) {
  if (driveMode == next) return;
  driveMode = next;
  Serial.printf("MODE: %s\n", modeName(driveMode));
}

int signOf(int value) {
  if (value > 0) return 1;
  if (value < 0) return -1;
  return 0;
}

int clampPwm(int value) {
  return constrain(value, -255, 255);
}

int withMinimumEffectivePwm(int value) {
  if (value == 0) return 0;
  int magnitude = abs(value);
  if (magnitude < MIN_EFFECTIVE_PWM) {
    magnitude = MIN_EFFECTIVE_PWM;
  }
  return signOf(value) * magnitude;
}

int rampToward(int current, int target, int stepUp, int stepDown) {
  if (current == target) return current;

  const bool sameDirection = (current == 0) || (target == 0) ||
                             (signOf(current) == signOf(target));
  const bool increasingMagnitude =
      sameDirection && (abs(target) > abs(current));
  const int step = increasingMagnitude ? stepUp : stepDown;

  if (current < target) {
    return min(current + step, target);
  }
  return max(current - step, target);
}

float applyExpo(float value, float expo) {
  const float curved = value * value * value;
  return (1.0f - expo) * value + expo * curved;
}

float readTrigger01(uint8_t rawValue) {
  if (rawValue <= TRIGGER_DEADZONE) return 0.0f;
  const float normalized =
      (float)(rawValue - TRIGGER_DEADZONE) / (float)(255 - TRIGGER_DEADZONE);
  return constrain(applyExpo(normalized, EXPO_THROTTLE), 0.0f, 1.0f);
}

float readStickAxis01(int8_t rawValue) {
  const int value = (int)rawValue;
  if (abs(value) <= STICK_DEADZONE) return 0.0f;

  const float denominator = value > 0 ? (127.0f - STICK_DEADZONE)
                                      : (128.0f - STICK_DEADZONE);
  const float normalized =
      (float)(abs(value) - STICK_DEADZONE) / denominator;
  const float signedValue = (value > 0 ? 1.0f : -1.0f) * normalized;
  return constrain(applyExpo(signedValue, EXPO_STEERING), -1.0f, 1.0f);
}

bool movementInputsNeutral() {
  return Ps3.data.analog.button.r2 <= TRIGGER_DEADZONE &&
         Ps3.data.analog.button.l2 <= TRIGGER_DEADZONE &&
         !Ps3.data.button.l1;
}

void writeRawMotor(uint8_t in1, uint8_t in2, uint8_t pwmChannel,
                   int signedPwm) {
  const int pwm = abs(clampPwm(signedPwm));

  if (signedPwm > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (signedPwm < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  ledcWrite(pwmChannel, pwm);
}

void brakeRawMotor(uint8_t in1, uint8_t in2, uint8_t pwmChannel,
                   int brakePower) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
  ledcWrite(pwmChannel, constrain(brakePower, 0, 255));
}

void writeMotorOutputs(int leftPwm, int rightPwm) {
  if (INVERT_LEFT_MOTOR) leftPwm = -leftPwm;
  if (INVERT_RIGHT_MOTOR) rightPwm = -rightPwm;

  const int motorAPwm = MOTOR_A_IS_LEFT ? leftPwm : rightPwm;
  const int motorBPwm = MOTOR_A_IS_LEFT ? rightPwm : leftPwm;

  digitalWrite(PIN_STBY, HIGH);
  writeRawMotor(PIN_AIN1, PIN_AIN2, PWM_CHANNEL_A, motorAPwm);
  writeRawMotor(PIN_BIN1, PIN_BIN2, PWM_CHANNEL_B, motorBPwm);
}

void brakeMotors(int brakePower) {
  digitalWrite(PIN_STBY, HIGH);
  brakeRawMotor(PIN_AIN1, PIN_AIN2, PWM_CHANNEL_A, brakePower);
  brakeRawMotor(PIN_BIN1, PIN_BIN2, PWM_CHANNEL_B, brakePower);
}

void disableMotors() {
  ledcWrite(PWM_CHANNEL_A, 0);
  ledcWrite(PWM_CHANNEL_B, 0);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  digitalWrite(PIN_STBY, LOW);
  actualLeftPwm = 0;
  actualRightPwm = 0;
  targetLeftPwm = 0;
  targetRightPwm = 0;
}

void hardBrakeThenDisable(uint32_t brakeTimeMs) {
  brakeMotors(EMERGENCY_BRAKE_POWER);
  delay(brakeTimeMs);
  disableMotors();
}

void enterEmergencyStop() {
  Serial.println("EMERGENCY: hard brake, motor driver disabled");
  hardBrakeThenDisable(EMERGENCY_BRAKE_TIME_MS);
  setState(RobotState::EMERGENCY_STOP);
}

void enterFailsafe(const char* reason) {
  Serial.printf("FAILSAFE: %s\n", reason);
  hardBrakeThenDisable(EMERGENCY_BRAKE_TIME_MS);
  setState(RobotState::FAILSAFE);
}

bool tryArmRobot() {
  if (!Ps3.isConnected()) {
    Serial.println("ARM BLOCKED: controller is not connected");
    return false;
  }

  if (!movementInputsNeutral()) {
    Serial.println("ARM BLOCKED: release R2, L2, and L1 first");
    return false;
  }

  directionBrakeUntilMs = 0;
  actualLeftPwm = 0;
  actualRightPwm = 0;
  targetLeftPwm = 0;
  targetRightPwm = 0;
  digitalWrite(PIN_STBY, HIGH);
  setState(RobotState::ARMED);
  return true;
}

DriveCommand buildDriveCommand() {
  DriveCommand command;
  const ModeParams params = currentModeParams();
  const float throttle = readTrigger01(Ps3.data.analog.button.r2);
  const float steering = readStickAxis01(Ps3.data.analog.stick.lx);
  const uint8_t brakeRaw = Ps3.data.analog.button.l2;

  if (brakeRaw > TRIGGER_DEADZONE) {
    command.brake = true;
    command.brakePower =
        map(brakeRaw, TRIGGER_DEADZONE + 1, 255, BRAKE_MIN, BRAKE_MAX);
    command.brakePower = constrain(command.brakePower, BRAKE_MIN, BRAKE_MAX);
    return command;
  }

  if (Ps3.data.button.left && !Ps3.data.button.right) {
    command.leftTarget = -params.spinPwm;
    command.rightTarget = params.spinPwm;
  } else if (Ps3.data.button.right && !Ps3.data.button.left) {
    command.leftTarget = params.spinPwm;
    command.rightTarget = -params.spinPwm;
  } else {
    int basePwm = 0;
    int driveLimit = params.maxForwardPwm;

    if (Ps3.data.button.l1) {
      basePwm = -params.maxReversePwm;
      driveLimit = params.maxReversePwm;
    } else if (throttle > 0.0f) {
      basePwm = (int)lroundf(throttle * params.maxForwardPwm);
      driveLimit = params.maxForwardPwm;
    }

    if (basePwm != 0) {
      const int steeringPwm =
          (int)lroundf(steering * params.steeringGain * driveLimit);
      command.leftTarget = basePwm + steeringPwm;
      command.rightTarget = basePwm - steeringPwm;

      const int biggest =
          max(abs(command.leftTarget), abs(command.rightTarget));
      if (biggest > driveLimit) {
        command.leftTarget =
            (int)lroundf((float)command.leftTarget * driveLimit / biggest);
        command.rightTarget =
            (int)lroundf((float)command.rightTarget * driveLimit / biggest);
      }
    }
  }

  command.leftTarget = clampPwm((int)lroundf(command.leftTarget * LEFT_MOTOR_TRIM));
  command.rightTarget =
      clampPwm((int)lroundf(command.rightTarget * RIGHT_MOTOR_TRIM));

  command.leftTarget = withMinimumEffectivePwm(command.leftTarget);
  command.rightTarget = withMinimumEffectivePwm(command.rightTarget);
  return command;
}

bool needsDirectionProtection(int current, int target) {
  return current != 0 && target != 0 && signOf(current) != signOf(target) &&
         abs(current) > REVERSE_ENTRY_THRESHOLD;
}

void applyDriveCommand(const DriveCommand& command) {
  const ModeParams params = currentModeParams();
  const uint32_t now = millis();

  if (command.brake) {
    brakeMotors(command.brakePower);
    actualLeftPwm = rampToward(actualLeftPwm, 0, command.brakePower,
                               command.brakePower);
    actualRightPwm = rampToward(actualRightPwm, 0, command.brakePower,
                                command.brakePower);
    targetLeftPwm = 0;
    targetRightPwm = 0;
    return;
  }

  targetLeftPwm = command.leftTarget;
  targetRightPwm = command.rightTarget;

  if (needsDirectionProtection(actualLeftPwm, targetLeftPwm) ||
      needsDirectionProtection(actualRightPwm, targetRightPwm)) {
    directionBrakeUntilMs = now + REVERSE_BRAKE_TIME_MS;
  }

  if (directionBrakeUntilMs > now) {
    brakeMotors(BRAKE_MAX);
    actualLeftPwm = rampToward(actualLeftPwm, 0, params.rampUp,
                               max(params.rampDown, REVERSE_RAMP_DOWN));
    actualRightPwm = rampToward(actualRightPwm, 0, params.rampUp,
                                max(params.rampDown, REVERSE_RAMP_DOWN));
    return;
  }

  if ((targetLeftPwm < 0 && actualLeftPwm > REVERSE_ENTRY_THRESHOLD) ||
      (targetRightPwm < 0 && actualRightPwm > REVERSE_ENTRY_THRESHOLD)) {
    targetLeftPwm = 0;
    targetRightPwm = 0;
  }

  const bool reverseActive =
      targetLeftPwm < 0 || targetRightPwm < 0 || actualLeftPwm < 0 ||
      actualRightPwm < 0;
  const int rampUp = reverseActive ? REVERSE_RAMP_UP : params.rampUp;
  const int rampDown = reverseActive ? REVERSE_RAMP_DOWN : params.rampDown;

  if (targetLeftPwm == 0 && targetRightPwm == 0 &&
      (actualLeftPwm != 0 || actualRightPwm != 0)) {
    brakeMotors(SOFT_BRAKE_ON_THROTTLE_RELEASE);
    actualLeftPwm = rampToward(actualLeftPwm, 0, rampUp, rampDown);
    actualRightPwm = rampToward(actualRightPwm, 0, rampUp, rampDown);
    return;
  }

  actualLeftPwm = rampToward(actualLeftPwm, targetLeftPwm, rampUp, rampDown);
  actualRightPwm = rampToward(actualRightPwm, targetRightPwm, rampUp, rampDown);
  writeMotorOutputs(actualLeftPwm, actualRightPwm);
}

void updateModeButtons() {
  if (Ps3.data.button.triangle) {
    setDriveMode(DriveMode::ATTACK);
  } else if (Ps3.data.button.cross) {
    setDriveMode(DriveMode::NORMAL);
  } else if (Ps3.data.button.square) {
    setDriveMode(DriveMode::PRECISION);
  }
}

void printDebugLine() {
  const uint32_t now = millis();
  if (now - lastDebugMs < DEBUG_INTERVAL_MS) return;
  lastDebugMs = now;

  const bool connected = Ps3.isConnected();
  if (!connected) {
    Serial.printf("DEBUG state=%s controller=DISCONNECTED\n", stateName(state));
    return;
  }

  Serial.printf(
      "DEBUG state=%s mode=%s batt=%d age=%lu R2=%u L2=%u L1=%d LX=%d "
      "targetL=%d targetR=%d actualL=%d actualR=%d\n",
      stateName(state), modeName(driveMode), (int)Ps3.data.status.battery,
      (unsigned long)(now - lastDataMs),
      (unsigned)Ps3.data.analog.button.r2,
      (unsigned)Ps3.data.analog.button.l2, Ps3.data.button.l1 ? 1 : 0,
      (int)Ps3.data.analog.stick.lx, targetLeftPwm, targetRightPwm,
      actualLeftPwm, actualRightPwm);
}

void onPs3Data() {
  lastDataMs = millis();
}

void onPs3Connected() {
  lastDataMs = millis();
  Serial.println("EVENT: PS3 CONNECTED");
  Ps3.setPlayer(1);
}

void onPs3Disconnected() {
  Serial.println("EVENT: PS3 DISCONNECTED");
}

void setupMotorPins() {
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);

  ledcSetup(PWM_CHANNEL_A, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcSetup(PWM_CHANNEL_B, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_PWMA, PWM_CHANNEL_A);
  ledcAttachPin(PIN_PWMB, PWM_CHANNEL_B);

  disableMotors();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  setupMotorPins();

  Serial.println();
  Serial.println("=== ROBOSUMO RC - ESP32 PS3 TB6612FNG ===");
  Serial.printf("PS3_MASTER_MAC: %s\n", PS3_MASTER_MAC);
  Serial.println("Pins: PWMA=32 AIN1=25 AIN2=33 PWMB=12 BIN1=27 BIN2=14 STBY=26");
  Serial.println("START=arm | O=emergency | R2=forward | L2=brake | L1=reverse");
  Serial.println("Triangle=attack | X=normal | Square=precision | Dpad L/R=spin");

  Ps3.attach(onPs3Data);
  Ps3.attachOnConnect(onPs3Connected);
  Ps3.attachOnDisconnect(onPs3Disconnected);

  const bool ok = Ps3.begin(PS3_MASTER_MAC);
  Serial.printf("Ps3.begin result: %s\n", ok ? "OK" : "FAILED");
  Serial.printf("ESP32 PS3 host address: %s\n", Ps3.getAddress().c_str());
  Serial.println("Press PS, release R2/L2/L1, then press START.");
}

void loop() {
  const uint32_t now = millis();
  const bool connected = Ps3.isConnected();

  if (connected != lastConnected) {
    lastConnected = connected;
    Serial.printf("CONTROLLER: %s\n", connected ? "CONNECTED" : "DISCONNECTED");
  }

  if (!connected) {
    if (state != RobotState::FAILSAFE) {
      enterFailsafe("controller disconnected");
    }
    printDebugLine();
    delay(10);
    return;
  }

  if (state == RobotState::ARMED && now - lastDataMs > FAILSAFE_TIMEOUT_MS) {
    enterFailsafe("controller data timeout");
    printDebugLine();
    delay(10);
    return;
  }

  if (Ps3.data.button.circle && state == RobotState::ARMED) {
    enterEmergencyStop();
    printDebugLine();
    delay(10);
    return;
  }

  if (state != RobotState::ARMED) {
    disableMotors();
    if (Ps3.data.button.start && !Ps3.data.button.circle) {
      tryArmRobot();
    }
    printDebugLine();
    delay(10);
    return;
  }

  updateModeButtons();
  const DriveCommand command = buildDriveCommand();
  applyDriveCommand(command);
  printDebugLine();
  delay(10);
}
