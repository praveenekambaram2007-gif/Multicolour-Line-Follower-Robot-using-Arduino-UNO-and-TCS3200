/*
  MULTICOLOUR LINE FOLLOWER - Arduino UNO + TCS3200 + L298N
  ----------------------------------------------------------------
  Hardware assumed:
    Arduino UNO
    TCS3200 colour sensor
    L298N motor driver
    2 DC geared motors
    2 digital-output IR line sensors

  WIRING
  ------
  L298N:
    ENA -> D5   (remove ENA jumper if using PWM)
    IN1 -> D2
    IN2 -> D3
    IN3 -> D4
    ENB -> D6   (remove ENB jumper if using PWM)
    IN4 -> D7

  TCS3200:
    S0  -> D8
    S1  -> D9
    S2  -> D10
    S3  -> D11
    OUT -> D12
    VCC -> 5V (check your module's voltage requirement)
    GND -> GND

  IR sensors:
    LEFT sensor OUT  -> A0
    RIGHT sensor OUT -> A1
    VCC -> 5V, GND -> GND

  IMPORTANT:
    1. All grounds must be connected together.
    2. This sketch assumes IR sensor output LOW on a dark/black line.
       Change LINE_DETECTED_LEVEL if your module behaves oppositely.
    3. TCS3200 colour thresholds depend on lighting and sensor distance.
       Calibrate the values in detectColour() for your track.
    4. The robot follows the line using the two IR sensors. When a
       coloured patch is detected, it briefly stops and prints the
       detected colour in Serial Monitor. You can add colour-specific
       actions in the switch statement in loop().
*/

const byte ENA = 5;
const byte IN1 = 2;
const byte IN2 = 3;
const byte IN3 = 4;
const byte ENB = 6;
const byte IN4 = 7;

const byte IR_LEFT  = A0;
const byte IR_RIGHT = A1;

const byte TCS_S0  = 8;
const byte TCS_S1  = 9;
const byte TCS_S2  = 10;
const byte TCS_S3  = 11;
const byte TCS_OUT = 12;

// TCS3200 output scaling: S0 HIGH + S1 LOW = 20%
const byte MOTOR_SPEED = 150;
const byte TURN_SPEED  = 145;
const byte LINE_DETECTED_LEVEL = LOW;

enum Colour {
  COLOUR_NONE,
  COLOUR_RED,
  COLOUR_GREEN,
  COLOUR_BLUE,
  COLOUR_UNKNOWN
};

unsigned long lastColourAction = 0;
const unsigned long COLOUR_COOLDOWN_MS = 900;

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(IR_LEFT, INPUT);
  pinMode(IR_RIGHT, INPUT);

  pinMode(TCS_S0, OUTPUT);
  pinMode(TCS_S1, OUTPUT);
  pinMode(TCS_S2, OUTPUT);
  pinMode(TCS_S3, OUTPUT);
  pinMode(TCS_OUT, INPUT);

  digitalWrite(TCS_S0, HIGH);
  digitalWrite(TCS_S1, LOW);

  stopMotors();
  Serial.println(F("Multicolour line follower ready"));
}

void loop() {
  // Check colour patches periodically. Avoid repeatedly triggering
  // while the sensor remains over the same coloured patch.
  Colour colour = readColour();

  if (colour != COLOUR_NONE &&
      millis() - lastColourAction >= COLOUR_COOLDOWN_MS) {
    lastColourAction = millis();

    stopMotors();
    Serial.print(F("Detected colour: "));
    Serial.println(colourName(colour));

    // Edit these actions to match your project's track rules.
    // Current default: pause briefly for every recognised colour,
    // then continue line following.
    switch (colour) {
      case COLOUR_RED:
        delay(250);
        break;

      case COLOUR_GREEN:
        delay(250);
        break;

      case COLOUR_BLUE:
        delay(250);
        break;

      case COLOUR_UNKNOWN:
      case COLOUR_NONE:
      default:
        break;
    }
  }

  followLine();
}

// -------------------- LINE FOLLOWING --------------------

void followLine() {
  int leftState  = digitalRead(IR_LEFT);
  int rightState = digitalRead(IR_RIGHT);

  bool leftOnLine  = (leftState == LINE_DETECTED_LEVEL);
  bool rightOnLine = (rightState == LINE_DETECTED_LEVEL);

  if (leftOnLine && rightOnLine) {
    moveForward(MOTOR_SPEED);
  } else if (leftOnLine && !rightOnLine) {
    turnLeft(TURN_SPEED);
  } else if (!leftOnLine && rightOnLine) {
    turnRight(TURN_SPEED);
  } else {
    // Both sensors see the floor. Continue slowly; adjust this
    // behaviour if your track uses a different sensor arrangement.
    moveForward(110);
  }
}

// -------------------- TCS3200 COLOUR READING --------------------

unsigned long readFrequency(bool s2, bool s3) {
  digitalWrite(TCS_S2, s2);
  digitalWrite(TCS_S3, s3);
  delay(3);

  // TCS3200 outputs a pulse train. A timeout prevents the program
  // from hanging if the sensor is disconnected.
  unsigned long pulse = pulseIn(TCS_OUT, LOW, 30000UL);
  if (pulse == 0) return 0;

  // Pulse period is inversely proportional to frequency.
  return 1000000UL / pulse;
}

Colour readColour() {
  // TCS3200 filter selection:
  // LOW, LOW  = red
  // HIGH,HIGH = green
  // LOW, HIGH = blue
  unsigned long red   = readFrequency(LOW, LOW);
  unsigned long green = readFrequency(HIGH, HIGH);
  unsigned long blue  = readFrequency(LOW, HIGH);

  if (red == 0 || green == 0 || blue == 0) {
    return COLOUR_NONE;
  }

  unsigned long total = red + green + blue;
  if (total < 30) return COLOUR_NONE;

  float r = (float)red / total;
  float g = (float)green / total;
  float b = (float)blue / total;

  // These are starter thresholds, not universal values.
  // Open Serial Monitor and tune them using your actual red,
  // green and blue track samples.
  if (r > 0.42 && r > g * 1.20 && r > b * 1.20) {
    return COLOUR_RED;
  }

  if (g > 0.40 && g > r * 1.15 && g > b * 1.15) {
    return COLOUR_GREEN;
  }

  if (b > 0.38 && b > r * 1.15 && b > g * 1.15) {
    return COLOUR_BLUE;
  }

  return COLOUR_UNKNOWN;
}

const char* colourName(Colour colour) {
  switch (colour) {
    case COLOUR_RED:     return "RED";
    case COLOUR_GREEN:   return "GREEN";
    case COLOUR_BLUE:    return "BLUE";
    case COLOUR_UNKNOWN: return "UNKNOWN";
    default:             return "NONE";
  }
}

// -------------------- MOTOR CONTROL --------------------

void moveForward(byte speedValue) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speedValue);
  analogWrite(ENB, speedValue);
}

void turnLeft(byte speedValue) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, speedValue);
}

void turnRight(byte speedValue) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, speedValue);
  analogWrite(ENB, 0);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
