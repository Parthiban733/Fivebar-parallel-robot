/*
 * ======================================================================================
 * Teensy 4.0 / 4.1 — Pneumatic Cylinder & Valve Controller (Z-Axis / Pen Actuator)
 * 5-Bar Parallel Robot Digital Twin Hardware Interface
 * ======================================================================================
 * 
 * Hardware Connections:
 *   EXTERNAL 5V Power Supply:
 *     - External 5V (+)  -----> Relay Module VCC & Servo VCC (RED wire)
 *     - External 5V GND  -----> Servo GND (BROWN/BLACK) & Relay GND & Teensy GND (COMMON GROUND)
 *     *** CAUTION: NEVER power the servo motor from Teensy Vin / 5V pin! ***
 *     *** Servos draw up to 1.5A stall current, which trips the PC USB port and turns Teensy OFF! ***
 * 
 *   Teensy 4.0 / 4.1 Signal Connections:
 *     - Teensy GND        -----> External 5V GND (Common Ground)
 *     - Teensy Pin 1      -----> Relay Module IN (Z-Axis Up/Down Cylinder Relay)
 *     - Teensy Pin 2      -----> Servo Signal (ORANGE/YELLOW PWM wire)
 *     - Teensy Pin 13     -----> Built-in LED (Mirrors cylinder DOWN / active state)
 * 
 *   Inductive Protection (Back-EMF Prevention):
 *     - Place a 1N4007 flyback diode across the Pneumatic Solenoid Valve coil
 *       (Cathode/stripe to +12V/+24V supply, Anode to relay switched terminal).
 *       Without this diode, 200V+ inductive kickback will crash or reset the Teensy!
 * 
 * Actuator Specifications (Completely Decoupled & Independent):
 *   - Relay (Pin 1 - Cylinder Up / Down):
 *       * Cylinder DOWN (Active / Drawing) : Relay ON (HIGH)
 *       * Cylinder UP   (Idle / Retracted) : Relay OFF (LOW)
 *   - Valve Servo (Pin 2 - Gripper / Valve Open / Close):
 *       * 130° : Valve OFF / Gripper CLOSED
 *       * 70°  : Valve OPEN / Gripper OPEN
 * 
 * USB Serial Protocol (115200 baud, non-blocking):
 *   Commands accepted (case-insensitive, '\n' or '\r' terminated):
 *     "Z UP"    / "UP"    / "Z 1"    / "PEN UP"    -> Cylinder UP (Relay OFF)
 *     "Z DOWN"  / "DOWN"  / "Z 0"    / "PEN DOWN"  -> Cylinder DOWN (Relay ON)
 *     "Z <val>"                                    -> val > 0 : UP, val <= 0 : DOWN
 *     "TOGGLE"                                     -> Toggles Cylinder between UP and DOWN
 *     "VALVE OPEN"  / "GRIPPER OPEN" / "VALVE 70"  -> Actuates Servo to 70° (Open)
 *     "VALVE CLOSE" / "GRIPPER CLOSE"/ "VALVE 130" -> Actuates Servo to 130° (Closed)
 *     "VALVE TOGGLE"/ "GRIPPER TOGGLE"             -> Toggles between 70° and 130°
 *     "VALVE <deg>" / "SERVO <deg>" / "GRIPPER <deg> -> Specified angle (0-180)
 *     "RELAY ON"                                   -> Manually turns Relay ON
 *     "RELAY OFF"                                  -> Manually turns Relay OFF
 *     "STATUS"  / "?"                              -> Queries current state ("STATUS: Z UP | VALVE: OFF (130 DEG)")
 *     "PING"                                       -> Ping response ("PONG: TEENSY40_Z_RELAY_VALVE")
 *     "ESTOP"                                      -> Emergency Stop: sets Cylinder UP (Relay OFF)
 * 
 * Replies:
 *     "OK: Z UP"
 *     "OK: Z DOWN"
 *     "OK: VALVE OPEN (70 DEG)"
 *     "OK: VALVE OFF (130 DEG)"
 *     "OK: VALVE <deg> DEG"
 *     "OK: RELAY ON"
 *     "OK: RELAY OFF"
 *     "STATUS: Z UP | VALVE: OFF (130 DEG)" / "STATUS: Z DOWN | VALVE: OPEN (70 DEG)"
 *     "PONG: TEENSY40_Z_RELAY_VALVE"
 * ======================================================================================
 */

#include <Arduino.h>
#include <PWMServo.h>  // Native Teensy hardware PWM library

// ---------------- Pin Configuration ----------------
#define RELAY_PIN         1      // Digital output pin connected to Relay Module IN (Z-Axis / Up-Down)
#define SERVO_PIN         2      // Digital output pin connected to Servo PWM signal (Valve Actuator)
#define STATUS_LED_PIN    13     // Teensy 4.0 / 4.1 onboard LED
#define SERIAL_BAUD       115200 // Serial baudrate (Teensy USB Serial runs at full 480 Mbps)

/* 
 * RELAY_ACTIVE_LOW:
 *   Set to 1 if your relay module turns ON when input is LOW (common for 5V optocoupled relays).
 *   Set to 0 if your relay module turns ON when input is HIGH (common for 3.3V logic SSR / MOSFETs).
 */
#define RELAY_ACTIVE_LOW  0

// ---------------- Valve Servo Angles ----------------
#define VALVE_ANGLE_OFF   130    // 130 degrees = Valve OFF (closed)
#define VALVE_ANGLE_OPEN  70     // 70 degrees  = Valve OPEN

// Cylinder logical state definition
enum CylinderState {
    CYLINDER_UP   = 0,
    CYLINDER_DOWN = 1
};

// Valve logical state definition
enum ValveState {
    VALVE_STATE_OFF  = 0,
    VALVE_STATE_OPEN = 1
};

CylinderState currentZState = CYLINDER_UP;
ValveState currentValveState = VALVE_STATE_OFF;
int currentServoAngle = VALVE_ANGLE_OFF;

PWMServo valveServo;

// Serial input buffer
static const int BUFFER_SIZE = 64;
char rxBuffer[BUFFER_SIZE];
int rxIndex = 0;

// Apply physical output to relay pin and LED
void applyRelayOutput(bool energizeRelay) {
    if (RELAY_ACTIVE_LOW) {
        digitalWrite(RELAY_PIN, energizeRelay ? LOW : HIGH);
    } else {
        digitalWrite(RELAY_PIN, energizeRelay ? HIGH : LOW);
    }
    // Status LED: ON when DOWN/active, OFF when UP/safe
    digitalWrite(STATUS_LED_PIN, energizeRelay ? HIGH : LOW);
}

// Set servo valve to target angle (clamped 0 to 180)
void applyServoAngle(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    currentServoAngle = angle;
    valveServo.write(angle);
    if (angle == VALVE_ANGLE_OPEN) {
        currentValveState = VALVE_STATE_OPEN;
    } else if (angle == VALVE_ANGLE_OFF) {
        currentValveState = VALVE_STATE_OFF;
    }
}

void setZUp() {
    currentZState = CYLINDER_UP;
    applyRelayOutput(false);
    Serial.println("OK: Z UP");
}

void setZDown() {
    currentZState = CYLINDER_DOWN;
    applyRelayOutput(true);
    Serial.println("OK: Z DOWN");
}

void toggleZ() {
    if (currentZState == CYLINDER_UP) {
        setZDown();
    } else {
        setZUp();
    }
}

void setValveOpen() {
    applyServoAngle(VALVE_ANGLE_OPEN);
    Serial.println("OK: VALVE OPEN (70 DEG)");
}

void setValveOff() {
    applyServoAngle(VALVE_ANGLE_OFF);
    Serial.println("OK: VALVE OFF (130 DEG)");
}

void toggleValve() {
    if (currentValveState == VALVE_STATE_OPEN) {
        setValveOff();
    } else {
        setValveOpen();
    }
}

void setRelayManual(bool state) {
    currentZState = state ? CYLINDER_DOWN : CYLINDER_UP;
    applyRelayOutput(state);
    if (state) {
        Serial.println("OK: RELAY ON");
    } else {
        Serial.println("OK: RELAY OFF");
    }
}

void printStatus() {
    Serial.print("STATUS: Z ");
    Serial.print(currentZState == CYLINDER_DOWN ? "DOWN" : "UP");
    Serial.print(" | VALVE ");
    Serial.print(currentValveState == VALVE_STATE_OPEN ? "OPEN" : "OFF");
    Serial.print(" (");
    Serial.print(currentServoAngle);
    Serial.println(" DEG)");
}

// Process single text command string
void processCommand(char* cmd) {
    // Trim leading whitespace
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    // Convert to uppercase for case-insensitive matching
    for (int i = 0; cmd[i]; i++) {
        cmd[i] = toupper((unsigned char)cmd[i]);
    }

    // Trim trailing whitespace / newlines
    int len = strlen(cmd);
    while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
        cmd[--len] = '\0';
    }

    if (len == 0) return;

    // --- Core Command Logic Matches ---
    
    // E-STOP Command
    if (strcmp(cmd, "ESTOP") == 0) {
        setZUp();
        Serial.println("ALERT: EMERGENCY STOP EXECUTED");
        return;
    }

    // Status Queries
    if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "?") == 0) {
        printStatus();
        return;
    }

    // Ping
    if (strcmp(cmd, "PING") == 0) {
        Serial.println("PONG: TEENSY40_Z_RELAY_VALVE");
        return;
    }

    // Toggle Axis or Valve
    if (strcmp(cmd, "TOGGLE") == 0) {
        toggleZ();
        return;
    }
    if (strcmp(cmd, "VALVE TOGGLE") == 0) {
        toggleValve();
        return;
    }

    // Manual Relay Overrides
    if (strcmp(cmd, "RELAY ON") == 0) {
        setRelayManual(true);
        return;
    }
    if (strcmp(cmd, "RELAY OFF") == 0) {
        setRelayManual(false);
        return;
    }

    // Match Cylinder UP options
    if (strcmp(cmd, "Z UP") == 0 || strcmp(cmd, "UP") == 0 || strcmp(cmd, "ZUP") == 0 ||
        strcmp(cmd, "Z 1") == 0 || strcmp(cmd, "Z1") == 0 || strcmp(cmd, "PEN UP") == 0) {
        setZUp();
        return;
    }
    
    // Match Cylinder DOWN options
    if (strcmp(cmd, "Z DOWN") == 0 || strcmp(cmd, "DOWN") == 0 || strcmp(cmd, "ZDOWN") == 0 ||
        strcmp(cmd, "Z 0") == 0 || strcmp(cmd, "Z0") == 0 || strcmp(cmd, "PEN DOWN") == 0) {
        setZDown();
        return;
    }

    // Match Discrete Valve / Gripper Open/Close options
    if (strcmp(cmd, "VALVE OPEN") == 0 || strcmp(cmd, "VALVE ON") == 0 || strcmp(cmd, "VALVE 70") == 0 ||
        strcmp(cmd, "OPEN VALVE") == 0 || strcmp(cmd, "VALVE 1") == 0 ||
        strcmp(cmd, "GRIPPER OPEN") == 0 || strcmp(cmd, "GRIPPER ON") == 0 || strcmp(cmd, "OPEN GRIPPER") == 0) {
        setValveOpen();
        return;
    }
    if (strcmp(cmd, "VALVE CLOSE") == 0 || strcmp(cmd, "VALVE OFF") == 0 || strcmp(cmd, "VALVE 130") == 0 ||
        strcmp(cmd, "CLOSE VALVE") == 0 || strcmp(cmd, "VALVE 0") == 0 ||
        strcmp(cmd, "GRIPPER CLOSE") == 0 || strcmp(cmd, "GRIPPER OFF") == 0 || strcmp(cmd, "CLOSE GRIPPER") == 0) {
        setValveOff();
        return;
    }
    if (strcmp(cmd, "GRIPPER TOGGLE") == 0) {
        toggleValve();
        return;
    }

    // --- Dynamic String Parsing Parameters (Z <val>, VALVE <deg>, SERVO <deg>, GRIPPER <deg>) ---
    if (strncmp(cmd, "VALVE ", 6) == 0 || strncmp(cmd, "SERVO ", 6) == 0) {
        int parsedAngle = atoi(cmd + 6);
        applyServoAngle(parsedAngle);
        Serial.print("OK: VALVE ");
        Serial.print(currentServoAngle);
        Serial.println(" DEG");
        return;
    }
    if (strncmp(cmd, "GRIPPER ", 8) == 0) {
        int parsedAngle = atoi(cmd + 8);
        applyServoAngle(parsedAngle);
        Serial.print("OK: GRIPPER ");
        Serial.print(currentServoAngle);
        Serial.println(" DEG");
        return;
    }

    if (strncmp(cmd, "Z ", 2) == 0) {
        int val = atoi(cmd + 2);
        if (val > 0) {
            setZUp();
        } else {
            setZDown();
        }
        return;
    }

    // If no strings matched, reply with an error message
    Serial.print("ERROR: UNKNOWN_COMMAND: ");
    Serial.println(cmd);
}

void setup() {
    // Pin Mode Assignments
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(STATUS_LED_PIN, OUTPUT);
    
    // Safety Sequence Initialization
    applyRelayOutput(false); 
    valveServo.attach(SERVO_PIN);
    applyServoAngle(VALVE_ANGLE_OFF);

    // Turn on native high-speed serial pipe
    Serial.begin(SERIAL_BAUD);
}

void loop() {
    // Non-blocking serial receiver engine
    while (Serial.available() > 0) {
        char rc = Serial.read();
        
        if (rc == '\n' || rc == '\r') {
            if (rxIndex > 0) {
                rxBuffer[rxIndex] = '\0'; // Seal string array termination boundary
                processCommand(rxBuffer);
                rxIndex = 0;              // Purge buffer pointer index tracking
            }
        } 
        else {
            if (rxIndex < BUFFER_SIZE - 1) {
                rxBuffer[rxIndex++] = rc;
            }
        }
    }
}
