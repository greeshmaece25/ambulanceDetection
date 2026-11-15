
// AI Ambulance Detection - Traffic Light Controller
// Signal A = Ambulance route
// Signal B = Normal traffic route

// Signal A LEDs
#define A_RED     16
#define A_YELLOW  17
#define A_GREEN   18

// Signal B LEDs
#define B_RED     19
#define B_YELLOW  21
#define B_GREEN   22

// Traffic states
enum TrafficState {
  NORMAL,
  A_YELLOW_PHASE,
  ALL_RED_TO_A,
  AMBULANCE_GREEN,
  B_YELLOW_PHASE,
  ALL_RED_TO_B
};

TrafficState currentState = NORMAL;

unsigned long phaseStart = 0;

const unsigned long YELLOW_TIME = 2000;
const unsigned long ALL_RED_TIME = 1000;

// Turn both signals red
void allRed() {
  digitalWrite(A_RED, HIGH);
  digitalWrite(A_YELLOW, LOW);
  digitalWrite(A_GREEN, LOW);

  digitalWrite(B_RED, HIGH);
  digitalWrite(B_YELLOW, LOW);
  digitalWrite(B_GREEN, LOW);
}

// Initialize pins
void setup() {
  Serial.begin(115200);

  pinMode(A_RED, OUTPUT);
  pinMode(A_YELLOW, OUTPUT);
  pinMode(A_GREEN, OUTPUT);

  pinMode(B_RED, OUTPUT);
  pinMode(B_YELLOW, OUTPUT);
  pinMode(B_GREEN, OUTPUT);

  // Initial normal traffic
  allRed();

  digitalWrite(B_RED, LOW);
  digitalWrite(B_GREEN, HIGH);

  Serial.println("Traffic Light Controller Ready");
}

// Main program
void loop() {

  // Receive commands from Python
  while (Serial.available() > 0) {

    char command = Serial.read();

    // Ambulance detected
    if (command == 'A' && currentState == NORMAL) {

      digitalWrite(B_GREEN, LOW);
      digitalWrite(B_YELLOW, HIGH);

      currentState = A_YELLOW_PHASE;
      phaseStart = millis();

      Serial.println("Ambulance detected");
    }

    // Ambulance cleared
    else if (
      command == 'N' &&
      currentState == AMBULANCE_GREEN
    ) {

      digitalWrite(A_GREEN, LOW);
      digitalWrite(A_YELLOW, HIGH);

      currentState = B_YELLOW_PHASE;
      phaseStart = millis();

      Serial.println("Returning to normal traffic");
    }
  }

  unsigned long now = millis();

  switch (currentState) {

    case A_YELLOW_PHASE:

      if (now - phaseStart >= YELLOW_TIME) {
        allRed();

        currentState = ALL_RED_TO_A;
        phaseStart = now;
      }
      break;

    case ALL_RED_TO_A:

      if (now - phaseStart >= ALL_RED_TIME) {
        digitalWrite(A_RED, LOW);
        digitalWrite(A_GREEN, HIGH);

        currentState = AMBULANCE_GREEN;

        Serial.println("SIGNAL A GREEN");
      }
      break;

    case B_YELLOW_PHASE:

      if (now - phaseStart >= YELLOW_TIME) {
        allRed();

        currentState = ALL_RED_TO_B;
        phaseStart = now;
      }
      break;

    case ALL_RED_TO_B:

      if (now - phaseStart >= ALL_RED_TIME) {
        digitalWrite(B_RED, LOW);
        digitalWrite(B_GREEN, HIGH);

        currentState = NORMAL;

        Serial.println("SIGNAL B GREEN");
      }
      break;

    default:
      break;
  }
}
