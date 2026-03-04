// Line follower + simple maze solver for Arduino Nano + L298N + 7 digital IR sensors.

// ------------------------------
// Pin map (locked by request)
// ------------------------------
const uint8_t ENA_PIN = 5;   // PWM motor A enable
const uint8_t ENB_PIN = 6;   // PWM motor B enable
const uint8_t IN1_PIN = 8;   // motor A direction
const uint8_t IN2_PIN = 9;   // motor A direction
const uint8_t IN3_PIN = 10;  // motor B direction
const uint8_t IN4_PIN = 11;  // motor B direction

// Sensors ordered left -> right
const uint8_t SENSOR_PINS[7] = {2, 3, 4, 7, A0, A1, A2};
const int8_t SENSOR_WEIGHTS[7] = {-3, -2, -1, 0, 1, 2, 3};

// ------------------------------
// Feature flags and tune values
// ------------------------------
const bool MAZE_MODE = true;            // true: junction decisions enabled, false: pure racer mode
const bool SENSOR_ACTIVE_HIGH = false;  // set true if sensor outputs HIGH on black line
const bool FAST_PROFILE = false;        // false = safe profile, true = faster profile
const bool DEBUG_SERIAL = true;

const int BASE_PWM_SAFE = 110;
const int BASE_PWM_FAST = 145;
const int MIN_PWM = 70;
const int MAX_PWM = 220;

const float KP = 22.0f;
const float KD = 14.0f;

const uint16_t LOST_LINE_THRESHOLD_LOOPS = 12;
const int SEARCH_PWM = 100;
const int SHARP_TURN_BOOST = 24;
const int SHARP_TURN_BASE_REDUCTION = 20;

const uint8_t NODE_CONFIRM_LOOPS = 4;      // how long a node pattern must persist before we trust it
const uint8_t REACQUIRE_CENTER_LOOPS = 3;  // center sensor stable count to finish a turn
const uint16_t STRAIGHT_COMMIT_MS = 110;   // push through intersection before resuming PD

// Bit masks for 7 sensors (S0..S6 = bit0..bit6)
const uint8_t CENTER_MASK = 0b0001000;
const uint8_t LEFT_EDGE_MASK = 0b0000011;
const uint8_t RIGHT_EDGE_MASK = 0b1100000;
const uint8_t NEAR_CENTER_MASK = 0b0011100;

enum EventType : uint8_t {
  EVENT_FOLLOW = 0,
  EVENT_SHARP_LEFT,
  EVENT_SHARP_RIGHT,
  EVENT_NODE_CANDIDATE,
  EVENT_DEAD_END
};

enum TurnDecision : uint8_t {
  DECIDE_NONE = 0,
  DECIDE_LEFT,
  DECIDE_STRAIGHT,
  DECIDE_RIGHT,
  DECIDE_UTURN
};

enum RobotState : uint8_t {
  STATE_FOLLOW = 0,
  STATE_DECIDE,
  STATE_EXECUTE_TURN,
  STATE_LOST_RECOVERY
};

RobotState state = STATE_FOLLOW;
TurnDecision pendingDecision = DECIDE_NONE;

float lastError = 0.0f;
int8_t lastSeenDirection = 1;  // -1 left, +1 right
uint16_t lostLineCounter = 0;
uint8_t nodeConfirmCounter = 0;
uint8_t centerReacquireCounter = 0;
bool turnStarted = false;
unsigned long turnStartMs = 0;
unsigned long lastDebugMs = 0;

int clampPwm(int value) {
  if (value < MIN_PWM) return MIN_PWM;
  if (value > MAX_PWM) return MAX_PWM;
  return value;
}

int currentBasePwm() {
  return FAST_PROFILE ? BASE_PWM_FAST : BASE_PWM_SAFE;
}

bool readSensorActive(uint8_t pin) {
  int raw = digitalRead(pin);
  return SENSOR_ACTIVE_HIGH ? (raw == HIGH) : (raw == LOW);
}

uint8_t readSensors(uint8_t &activeCount) {
  uint8_t mask = 0;
  activeCount = 0;

  for (uint8_t i = 0; i < 7; i++) {
    if (readSensorActive(SENSOR_PINS[i])) {
      mask |= (1U << i);
      activeCount++;
    }
  }

  return mask;
}

float computeErrorFromMask(uint8_t mask, uint8_t activeCount) {
  if (activeCount == 0) {
    return lastError;
  }

  int16_t weightedSum = 0;
  for (uint8_t i = 0; i < 7; i++) {
    if (mask & (1U << i)) {
      weightedSum += SENSOR_WEIGHTS[i];
    }
  }

  return (float)weightedSum / (float)activeCount;
}

void setMotorA(int speedCmd) {
  if (speedCmd >= 0) {
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
  } else {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, HIGH);
    speedCmd = -speedCmd;
  }
  analogWrite(ENA_PIN, constrain(speedCmd, 0, 255));
}

void setMotorB(int speedCmd) {
  if (speedCmd >= 0) {
    digitalWrite(IN3_PIN, HIGH);
    digitalWrite(IN4_PIN, LOW);
  } else {
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, HIGH);
    speedCmd = -speedCmd;
  }
  analogWrite(ENB_PIN, constrain(speedCmd, 0, 255));
}

void setMotors(int leftCmd, int rightCmd) {
  setMotorA(leftCmd);
  setMotorB(rightCmd);
}

EventType classifyEvent(uint8_t mask, uint8_t activeCount) {
  bool center = (mask & CENTER_MASK) != 0;
  bool leftEdge = (mask & LEFT_EDGE_MASK) != 0;
  bool rightEdge = (mask & RIGHT_EDGE_MASK) != 0;

  if (activeCount == 0) {
    return EVENT_DEAD_END;
  }

  // Wide patterns are typically T-junctions/crossroads.
  if (activeCount >= 5) {
    return EVENT_NODE_CANDIDATE;
  }

  // If center plus either edge is visible, we may be entering a branch.
  if ((leftEdge || rightEdge) && center) {
    return EVENT_NODE_CANDIDATE;
  }

  if (leftEdge && !center) {
    return EVENT_SHARP_LEFT;
  }

  if (rightEdge && !center) {
    return EVENT_SHARP_RIGHT;
  }

  return EVENT_FOLLOW;
}

bool nodeConfirmed(EventType eventType) {
  if (eventType == EVENT_NODE_CANDIDATE) {
    if (nodeConfirmCounter < 255) {
      nodeConfirmCounter++;
    }
  } else {
    nodeConfirmCounter = 0;
  }

  return nodeConfirmCounter >= NODE_CONFIRM_LOOPS;
}

TurnDecision chooseTurnLeftHand(uint8_t mask) {
  bool leftAvailable = (mask & LEFT_EDGE_MASK) != 0;
  bool straightAvailable = ((mask & CENTER_MASK) != 0) || ((mask & NEAR_CENTER_MASK) != 0);
  bool rightAvailable = (mask & RIGHT_EDGE_MASK) != 0;

  // Left-hand rule: left first, then straight, then right.
  if (leftAvailable) return DECIDE_LEFT;
  if (straightAvailable) return DECIDE_STRAIGHT;
  if (rightAvailable) return DECIDE_RIGHT;
  return DECIDE_UTURN;
}

void runPdFollow(float error, bool sharpHintLeft, bool sharpHintRight, int &leftCmd, int &rightCmd) {
  int basePwm = currentBasePwm();
  float derivative = error - lastError;
  float correction = (KP * error) + (KD * derivative);

  // On very sharp turns, slow down a bit and steer harder so we do not overshoot.
  if (sharpHintLeft || sharpHintRight) {
    basePwm -= SHARP_TURN_BASE_REDUCTION;
    correction *= 1.0f + ((float)SHARP_TURN_BOOST / 100.0f);
  }

  leftCmd = clampPwm(basePwm - (int)correction);
  rightCmd = clampPwm(basePwm + (int)correction);
}

void runLostRecovery(int &leftCmd, int &rightCmd) {
  // Spin toward the last side where the line was seen.
  leftCmd = (lastSeenDirection < 0) ? -SEARCH_PWM : SEARCH_PWM;
  rightCmd = (lastSeenDirection < 0) ? SEARCH_PWM : -SEARCH_PWM;
}

bool executeTurnUntilReacquire(TurnDecision decision, uint8_t mask, int &leftCmd, int &rightCmd) {
  if (!turnStarted) {
    turnStarted = true;
    turnStartMs = millis();
    centerReacquireCounter = 0;
  }

  bool centerSeen = (mask & CENTER_MASK) != 0;

  switch (decision) {
    case DECIDE_LEFT:
      leftCmd = -95;
      rightCmd = 120;
      break;
    case DECIDE_RIGHT:
      leftCmd = 120;
      rightCmd = -95;
      break;
    case DECIDE_STRAIGHT:
      leftCmd = 120;
      rightCmd = 120;
      if ((millis() - turnStartMs) >= STRAIGHT_COMMIT_MS) {
        turnStarted = false;
        centerReacquireCounter = 0;
        return true;
      }
      return false;
    case DECIDE_UTURN:
      leftCmd = 120;
      rightCmd = -120;
      break;
    default:
      leftCmd = 0;
      rightCmd = 0;
      turnStarted = false;
      centerReacquireCounter = 0;
      return true;
  }

  if (centerSeen) {
    if (centerReacquireCounter < 255) {
      centerReacquireCounter++;
    }
  } else {
    centerReacquireCounter = 0;
  }

  if (centerReacquireCounter >= REACQUIRE_CENTER_LOOPS) {
    turnStarted = false;
    centerReacquireCounter = 0;
    return true;
  }

  return false;
}

void printDebug(
    uint8_t mask,
    uint8_t activeCount,
    float error,
    EventType eventType,
    TurnDecision decision,
    int leftCmd,
    int rightCmd) {
  if (!DEBUG_SERIAL) return;

  unsigned long now = millis();
  if (now - lastDebugMs < 80) return;
  lastDebugMs = now;

  Serial.print("st=");
  Serial.print((int)state);
  Serial.print(" ev=");
  Serial.print((int)eventType);
  Serial.print(" dec=");
  Serial.print((int)decision);
  Serial.print(" m=");
  Serial.print(mask, BIN);
  Serial.print(" a=");
  Serial.print(activeCount);
  Serial.print(" e=");
  Serial.print(error, 3);
  Serial.print(" L=");
  Serial.print(leftCmd);
  Serial.print(" R=");
  Serial.println(rightCmd);
}

void setup() {
  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  for (uint8_t i = 0; i < 7; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  if (DEBUG_SERIAL) {
    Serial.begin(115200);
  }

  setMotors(0, 0);
  delay(500);
}

void loop() {
  uint8_t activeCount = 0;
  uint8_t mask = readSensors(activeCount);
  float error = computeErrorFromMask(mask, activeCount);
  EventType eventType = classifyEvent(mask, activeCount);

  if (error < -0.05f) {
    lastSeenDirection = -1;
  } else if (error > 0.05f) {
    lastSeenDirection = 1;
  }

  int leftCmd = 0;
  int rightCmd = 0;

  if (!MAZE_MODE) {
    // Racer mode: no junction decisions, only follow/sharp/lost behavior.
    bool sharpLeft = (eventType == EVENT_SHARP_LEFT);
    bool sharpRight = (eventType == EVENT_SHARP_RIGHT);

    if (eventType == EVENT_DEAD_END) {
      lostLineCounter++;
      if (lostLineCounter >= LOST_LINE_THRESHOLD_LOOPS) {
        runLostRecovery(leftCmd, rightCmd);
      } else {
        runPdFollow(error, sharpLeft, sharpRight, leftCmd, rightCmd);
      }
    } else {
      lostLineCounter = 0;
      runPdFollow(error, sharpLeft, sharpRight, leftCmd, rightCmd);
    }

    setMotors(leftCmd, rightCmd);
    printDebug(mask, activeCount, error, eventType, DECIDE_NONE, leftCmd, rightCmd);
    lastError = error;
    delay(5);
    return;
  }

  // Maze mode: finite state machine.
  switch (state) {
    case STATE_FOLLOW: {
      if (eventType == EVENT_DEAD_END) {
        lostLineCounter++;
        if (lostLineCounter >= LOST_LINE_THRESHOLD_LOOPS) {
          state = STATE_LOST_RECOVERY;
          nodeConfirmCounter = 0;
        }
      } else {
        lostLineCounter = 0;
      }

      if (state == STATE_FOLLOW && nodeConfirmed(eventType)) {
        pendingDecision = DECIDE_NONE;
        state = STATE_DECIDE;
      }

      bool sharpLeft = (eventType == EVENT_SHARP_LEFT);
      bool sharpRight = (eventType == EVENT_SHARP_RIGHT);
      runPdFollow(error, sharpLeft, sharpRight, leftCmd, rightCmd);
      break;
    }

    case STATE_DECIDE:
      pendingDecision = chooseTurnLeftHand(mask);
      turnStarted = false;
      state = STATE_EXECUTE_TURN;

      // Keep moving for this loop while transition happens.
      runPdFollow(error, false, false, leftCmd, rightCmd);
      break;

    case STATE_EXECUTE_TURN:
      if (executeTurnUntilReacquire(pendingDecision, mask, leftCmd, rightCmd)) {
        pendingDecision = DECIDE_NONE;
        state = STATE_FOLLOW;
        nodeConfirmCounter = 0;
      }
      break;

    case STATE_LOST_RECOVERY:
      runLostRecovery(leftCmd, rightCmd);
      if (activeCount > 0) {
        lostLineCounter = 0;
        nodeConfirmCounter = 0;
        state = STATE_FOLLOW;
      }
      break;
  }

  setMotors(leftCmd, rightCmd);
  printDebug(mask, activeCount, error, eventType, pendingDecision, leftCmd, rightCmd);

  lastError = error;
  delay(5);
}
