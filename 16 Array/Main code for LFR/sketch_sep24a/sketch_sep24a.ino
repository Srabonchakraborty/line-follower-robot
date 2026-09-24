#include <Wire.h>          // I2C communication library for OLED screen
#include <EEPROM.h>        // Library to read/write persistent memory
#include <ezButton.h>      // Debouncing library for physical push buttons
#include "SSD1306Ascii.h"  // Lightweight text-only OLED display library header
#include "SSD1306AsciiWire.h" // I2C driver interface for SSD1306Ascii

// --- Pin Definitions ---
#define AIN1 12 // Direction pin 1 for Left Motors
#define AIN2 11 // Direction pin 2 for Left Motors
#define PWMA 10 // PWM speed control pin for Left Motors

#define BIN1 7  // Direction pin 1 for Right Motors
#define BIN2 8  // Direction pin 2 for Right Motors
#define PWMB 9  // PWM speed control pin for Right Motors

#define BTN_UP A2     // Up navigation button pin
#define BTN_DOWN A1   // Down navigation button pin
#define BTN_SELECT A3 // Select / Confirm button pin
#define BTN_BACK 2    // Back / Exit button pin

#define S0 3        // Multiplexer select bit 0
#define S1 4        // Multiplexer select bit 1
#define S2 5        // Multiplexer select bit 2
#define S3 6        // Multiplexer select bit 3
#define MUX_SIG A0  // Multiplexer common analog signal input pin

// --- Button Debouncing ---
ezButton btnUp(BTN_UP);         // Initialize ezButton object for UP button
ezButton btnDown(BTN_DOWN);     // Initialize ezButton object for DOWN button
ezButton btnSelect(BTN_SELECT); // Initialize ezButton object for SELECT button
ezButton btnBack(BTN_BACK);     // Initialize ezButton object for BACK button

// --- Display Setup ---
#define I2C_ADDR 0x3C     // Default I2C address for SSD1306 OLED module
SSD1306AsciiWire oled;   // Instantiates OLED display driver over Wire I2C

// --- Enums ---
enum RunMode { MODE_NORMAL_PID, MODE_MAZE_DRY_RUN, MODE_MAZE_FAST_RUN }; // Defines running modes
enum JunctionType { JUNCT_NONE, JUNCT_LEFT_ONLY, JUNCT_RIGHT_ONLY, JUNCT_T, JUNCT_CROSS, JUNCT_DEAD_END, JUNCT_FINISH }; // Defines junction conditions

// --- Minimal EEPROM Structure ---
struct EMemory {
  int MIN[16];          // Array storing minimum calibration values for 16 sensors
  int MAX[16];          // Array storing maximum calibration values for 16 sensors
  float Kp, Ki, Kd;     // PID control gain parameters stored in EEPROM
  int BaseSpeed, MaxSpeed; // Motor speed limits stored in EEPROM
  char path[40];        // Stored optimized maze path sequence
  uint8_t pathLength;   // Length of saved maze path sequence
  uint16_t key = 8802;  // Unique signature key to verify EEPROM validity
};

const int EEPROM_ADDRESS = 0; // Starting EEPROM memory address for structure reading/writing

// --- Sensor Data ---
int arrayReading[16]; // Raw ADC readings from multiplexer (0-1023)
int minValue[16];     // Min baseline readings for black/white mapping
int maxValue[16];     // Max baseline readings for black/white mapping
int normalized[16];   // Scaled sensor readings mapped from 0 to 100
const int edge = 800; // Threshold boundary constant for edge error limits

// Angled array weights (Exponential weighting for outer wings)
const int weight[16] = {
  -edge, -520, -360, -200,
   -100, -50, -25, -10,
    10, 25, 50, 100,
   200, 360, 520, edge
}; // Geometric position weight map across 16 sensors

bool calibrated = false; // Calibration status flag

// --- Flash RAM Constants ---
const int CalibSpeed = 80;  // Rotation speed used during self-calibration routine
const int MinSpeed = 20;    // Minimum speed threshold for PID motor drive
const float KpBoost = 0.65f; // Dynamic gain multiplier applied at steep error angles
const float SpeedDrop = 0.08f; // Dynamic speed reduction factor when taking tight turns

// --- User Parameters ---
int BaseSpeed = 160; // Default cruising speed of the robot
int MaxSpeed = 210;  // Maximum permissible speed limit
float Kp = 0.85f;    // Default Proportional constant
float Ki = 0.00f;    // Default Integral constant
float Kd = 0.35f;    // Default Derivative constant

// --- Runtime Variables ---
char path[40];           // Array to hold recorded turn characters ('L','R','S','B')
uint8_t pathLength = 0;  // Total turn steps present in path array
uint8_t pathIndex = 0;   // Current step pointer during maze fast-run execution

RunMode currentRunMode = MODE_NORMAL_PID; // Default active operation mode

float Error = 0;             // Current deviation calculated from sensor array
float PrevError = 0;         // Previous loop error used for derivative calculations
float Integral = 0;          // Accumulated error integral buffer
unsigned long finishBoxTimer = 0; // Timer tracking duration over finish pad detection

// --- UI Navigation State Machine ---
enum MenuState {
  STATE_MAIN_MENU,
  STATE_RUN,
  STATE_CALIBRATE,
  STATE_PID_MENU,
  STATE_SPEED_MENU,
  STATE_ADV_MENU,
  STATE_SENSOR_DATA
}; // Master menu page enumeration

MenuState currentState = STATE_MAIN_MENU; // Active menu UI page tracker
bool needRedraw = true;                  // Flag triggering display refresh when set true

int mainMenuIndex = 0;                  // Highlighted cursor position on main menu page
const int MAIN_MENU_COUNT = 6;          // Total number of selectable items in main menu
const char* mainMenuItems[] = {         // Menu label string array
  "1. Start Run",
  "2. Calibrate",
  "3. PID Tuning",
  "4. Speed Setup",
  "5. Mode Select",
  "6. Live Sensors"
};

int pidMenuIndex = 0;             // Currently selected field inside PID menu
int speedMenuIndex = 0;           // Currently selected field inside Speed menu
unsigned long lastSensorUpdate = 0;// Millisecond timestamp tracking sensor screen updates

// --- Declarations ---
void readSensor();                                        // Reads 16 multiplexed sensor pins
void normalizeSensors();                                  // Scales raw sensor readings to 0-100 range
void calculateDynamicPID(float &outSpeed, float &outPID);  // Computes adaptive PID output and dynamic speed
JunctionType detectJunction();                            // Evaluates current sensor states to find turns/junctions
void handleJunction(JunctionType junct);                  // Takes tactical turn actions based on junction mode
void simplifyPath();                                      // Shortens maze path sequence algorithmically
void executeTurn(char turn);                              // Executes discrete directional motor turns

void stopMotors();                                        // Halts both motor channels immediately
void leftMotorForward(int speed);                         // Drives left motor in forward direction
void rightMotorForward(int speed);                        // Drives right motor in forward direction
void leftMotorBackward(int speed);                        // Drives left motor in reverse direction
void rightMotorBackward(int speed);                       // Drives right motor in reverse direction

void loadEEPROM();                                        // Loads saved variables and calibration from EEPROM
void saveEEPROM();                                        // Flashes current settings and calibration into EEPROM

void handleMainMenu();                                    // UI handler for main navigation screen
void handlePidMenu();                                     // UI handler for PID configuration page
void handleSpeedMenu();                                   // UI handler for speed configuration page
void handleAdvMenu();                                     // UI handler for mode selection screen
void handleSensorData();                                  // UI handler for live sensor debugging screen
void handleRun();                                         // Main track execution controller loop
void handleCalibrate();                                   // Executes auto-rotation sensor calibration

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200); // Opens hardware serial stream for debug output at 115200 baud

  Wire.begin();                   // Starts standard I2C bus communications
  Wire.setClock(400000L);         // Elevates I2C clock rate to 400kHz fast mode
  oled.begin(&Adafruit128x64, I2C_ADDR); // Initialises OLED driver to 128x64 pixels
  oled.setFont(System5x7);        // Sets default compact system font profile
  oled.clear();                   // Flushes OLED display buffer

  btnUp.setDebounceTime(35);      // Configures UP button noise debounce window to 35ms
  btnDown.setDebounceTime(35);    // Configures DOWN button noise debounce window to 35ms
  btnSelect.setDebounceTime(35);  // Configures SELECT button noise debounce window to 35ms
  btnBack.setDebounceTime(35);    // Configures BACK button noise debounce window to 35ms

  pinMode(S0, OUTPUT);            // Configures multiplexer address bit 0 as digital output
  pinMode(S1, OUTPUT);            // Configures multiplexer address bit 1 as digital output
  pinMode(S2, OUTPUT);            // Configures multiplexer address bit 2 as digital output
  pinMode(S3, OUTPUT);            // Configures multiplexer address bit 3 as digital output
  pinMode(MUX_SIG, INPUT);        // Configures analog input channel for reading multiplexer signal

  pinMode(PWMA, OUTPUT);          // Configures Left Motor PWM control pin as output
  pinMode(AIN1, OUTPUT);          // Configures Left Motor direction pin 1 as output
  pinMode(AIN2, OUTPUT);          // Configures Left Motor direction pin 2 as output
  pinMode(PWMB, OUTPUT);          // Configures Right Motor PWM control pin as output
  pinMode(BIN1, OUTPUT);          // Configures Right Motor direction pin 1 as output
  pinMode(BIN2, OUTPUT);          // Configures Right Motor direction pin 2 as output

  stopMotors();                   // Guarantees all motors are unpowered at initialization
  loadEEPROM();                   // Attempts to restore saved parameters from flash EEPROM
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  btnUp.loop();     // Refreshes input state machine for UP button
  btnDown.loop();   // Refreshes input state machine for DOWN button
  btnSelect.loop(); // Refreshes input state machine for SELECT button
  btnBack.loop();   // Refreshes input state machine for BACK button

  // Branches code execution based on current active user interface menu page
  switch (currentState) {
    case STATE_MAIN_MENU: handleMainMenu(); break;
    case STATE_RUN: handleRun(); break;
    case STATE_CALIBRATE: handleCalibrate(); break;
    case STATE_PID_MENU: handlePidMenu(); break;
    case STATE_SPEED_MENU: handleSpeedMenu(); break;
    case STATE_ADV_MENU: handleAdvMenu(); break;
    case STATE_SENSOR_DATA: handleSensorData(); break;
  }
}

// ==========================================
// CORE CONTROL ENGINE
// ==========================================

void normalizeSensors() {
  for (int i = 0; i < 16; i++) {
    long diff = maxValue[i] - minValue[i]; // Finds total calibration dynamic range
    if (diff > 0) {
      // Maps raw analog data linearly inside 0 to 100 percentage bound
      float temp = (long)(arrayReading[i] - minValue[i]) * 100 / diff;
      int norm = 100 - (int)constrain(temp, 0, 100); // Inverts scaled reading so black = 100
      normalized[i] = (norm < 12) ? 0 : norm; // Cuts off baseline sensor noise under 12%
    } else {
      normalized[i] = 0; // Default output if calibration limits are invalid
    }
  }
}

void calculateDynamicPID(float &activeBaseSpeed, float &PID_Value) {
  // --- LOOP & SPLIT PATH BIAS (For Circles, Diamonds, Hexagons) ---
  bool leftWingActive = (normalized[1] > 35 || normalized[2] > 35 || normalized[3] > 35);   // Detects line presence on left wing
  bool rightWingActive = (normalized[12] > 35 || normalized[13] > 35 || normalized[14] > 35); // Detects line presence on right wing
  bool centerEmpty = (normalized[7] < 25 && normalized[8] < 25);                           // Detects absence of line at middle sensors

  // When approaching a loop/split: center drops to 0 while both sides pick up lines.
  // Lock onto the LEFT branch of the loop to guide the robot smoothly through.
  if (leftWingActive && rightWingActive && centerEmpty) {
    for (int i = 8; i < 16; i++) {
      normalized[i] = 0; // Zeroes out right sensor inputs to force robot following left track branch
    }
  }

  float sum = 0;
  float totalSensorValue = 0;

  // Calculates weighted sum of line offset across sensor layout
  for (int i = 0; i < 16; i++) {
    sum += ((float)weight[i] * (float)normalized[i]);
    totalSensorValue += (float)normalized[i];
  }

  if (totalSensorValue > 0) {
    Error = sum / totalSensorValue; // Center of gravity error position computation
  } else {
    // Line loss recovery hysteresis: locks max error towards last known side direction
    Error = (PrevError < 0) ? -edge : edge;
  }

  Integral = constrain(Integral + Error, -800, 800); // Clamps integral windup within safe bounds

  float absError = abs(Error);
  float dynamicKp = Kp + (KpBoost * (absError / (float)edge));             // Dynamically increases Kp gain on sharper sharp errors
  float dynamicKd = Kd * (1.0f + (0.5f * (absError / (float)edge)));         // Dynamically increases Kd damping on sudden drift

  PID_Value = (Error * dynamicKp) + (Integral * Ki) + ((Error - PrevError) * dynamicKd); // Computes final PID adjustment term
  PrevError = Error; // Stores current error state for next differential cycle

  // Reduce speed dynamically on sharp curve entries
  float speedReduction = absError * SpeedDrop; // Computes speed dampening relative to error magnitude
  activeBaseSpeed = constrain(BaseSpeed - speedReduction, MinSpeed, MaxSpeed); // Applies bounded base speed
}

JunctionType detectJunction() {
  int activeCount = 0;
  int leftActive = 0, centerActive = 0, rightActive = 0;

  for (int i = 0; i < 16; i++) {
    if (normalized[i] > 50) {
      activeCount++;
      if (i < 5) leftActive++;
      else if (i < 11) centerActive++;
      else rightActive++;
    }
  }

  if (activeCount >= 13) return JUNCT_FINISH;

  if (leftActive >= 3 && rightActive >= 3 && centerActive >= 3) return JUNCT_CROSS;
  if (leftActive >= 3 && rightActive >= 3) return JUNCT_T;
  if (leftActive >= 3) return JUNCT_LEFT_ONLY;
  if (rightActive >= 3) return JUNCT_RIGHT_ONLY;

 
if (activeCount == 0) {
    delay(30);
    readSensor();
    normalizeSensors();
   
    int reCheckCount = 0;
    for (int k = 0; k < 16; k++) {
        if (normalized[k] > 40) reCheckCount++;
    }
   
    if (reCheckCount == 0) {
        return JUNCT_DEAD_END;
    }
}

  return JUNCT_NONE;
}
void handleRun() {
  // Checks for emergency exit back button press
  if (btnBack.isPressed()) {
    stopMotors();
    currentState = STATE_MAIN_MENU;
    needRedraw = true;
    return;
  }

  // Prevents running system if uncalibrated
  if (!calibrated) {
    oled.clear(); oled.setCursor(0, 3); oled.print(" CALIBRATE FIRST!");
    delay(1200); currentState = STATE_MAIN_MENU; needRedraw = true;
    return;
  }

  // Renders runtime UI initial frame
  if (needRedraw) {
    oled.clear();
    oled.setCursor(0, 1);
    oled.print("RUNNING - ");
    oled.print(currentRunMode == MODE_NORMAL_PID ? "OBSTACLE" : (currentRunMode == MODE_MAZE_DRY_RUN ? "DRY RUN" : "FAST RUN"));
    oled.setCursor(0, 4); oled.print("Press BACK to STOP");
    needRedraw = false;
    pathIndex = 0;
    finishBoxTimer = 0;
  }

  readSensor();       // Acquisition step
  normalizeSensors(); // Normalization step

  JunctionType junct = detectJunction(); // Turn classification step

  // Handle Stop Terminal Box on Obstacle Track
  if (junct == JUNCT_FINISH) {
    if (finishBoxTimer == 0) finishBoxTimer = millis(); // Starts timer upon seeing solid black bar
    if (millis() - finishBoxTimer > 120) { // Confirms finish box presence after 120ms verification delay
      stopMotors();
      oled.clear(); oled.setCursor(0, 3); oled.print(" FINISH REACHED!");
      delay(1500);
      currentState = STATE_MAIN_MENU;
      needRedraw = true;
      return;
    }
  } else {
    finishBoxTimer = 0; // Resets timer if pad presence was temporary noise
  }

  // Maze solving mode triggers hard turns; Obstacle mode relies purely on dynamic PID + loop bias
  if (junct != JUNCT_NONE && currentRunMode != MODE_NORMAL_PID) {
    handleJunction(junct);
  } else {
    float activeSpeed, pidVal;
    calculateDynamicPID(activeSpeed, pidVal); // Calculates target differential output

    // Computes individual PWM drive levels for motors
    float leftMotor = constrain(activeSpeed - pidVal, -MaxSpeed, MaxSpeed);
    float rightMotor = constrain(activeSpeed + pidVal, -MaxSpeed, MaxSpeed);

    // Drives left motor directional logic based on signed PWM result
    if (leftMotor < 0) leftMotorBackward(-leftMotor);
    else leftMotorForward(leftMotor);

    // Drives right motor directional logic based on signed PWM result
    if (rightMotor < 0) rightMotorBackward(-rightMotor);
    else rightMotorForward(rightMotor);
  }
}

void handleJunction(JunctionType junct) {
  if (junct == JUNCT_NONE || junct == JUNCT_FINISH) return;

 
  if (junct == JUNCT_DEAD_END) {
   
    leftMotorBackward(BaseSpeed * 0.8);
    rightMotorBackward(BaseSpeed * 0.8);
    delay(40);

   
    stopMotors();
    delay(20);
  } else {
    stopMotors();
    delay(15);
  }

  if (currentRunMode == MODE_MAZE_DRY_RUN) {
    char turnTaken = 'S';

    switch (junct) {
      case JUNCT_LEFT_ONLY:
      case JUNCT_T:
      case JUNCT_CROSS:
        turnTaken = 'L';
        break;
      case JUNCT_RIGHT_ONLY:
        readSensor(); normalizeSensors();
        if (detectJunction() == JUNCT_NONE) turnTaken = 'R';
        else turnTaken = 'S';
        break;
      case JUNCT_DEAD_END:
        turnTaken = 'B'; // U-Turn Action
        break;
    }

    executeTurn(turnTaken);
    if (pathLength < 39) {
      path[pathLength++] = turnTaken;
      path[pathLength] = '\0';
    }
  }
  else if (currentRunMode == MODE_MAZE_FAST_RUN) {
    if (pathIndex >= pathLength) {
      stopMotors();
      currentState = STATE_MAIN_MENU;
      needRedraw = true;
      return;
    }
    executeTurn(path[pathIndex++]);
  }
}

void executeTurn(char turn) {
  int turnSpeed = BaseSpeed * 0.75;
 
  switch (turn) {
    case 'L':
      leftMotorBackward(turnSpeed);
      rightMotorForward(turnSpeed);
      delay(150);
      while (analogRead(MUX_SIG) < 400) { readSensor(); }
      break;

    case 'R':
      leftMotorForward(turnSpeed);
      rightMotorBackward(turnSpeed);
      delay(150);
      while (analogRead(MUX_SIG) < 400) { readSensor(); }
      break;

   case 'B': // --- নিখুঁত U-TURN ---
   
    leftMotorForward(turnSpeed);
    rightMotorBackward(turnSpeed);
    delay(130);
   

    while (true) {
        readSensor();
        normalizeSensors();
       
       
        if (normalized[6] > 45 || normalized[7] > 45 || normalized[8] > 45 || normalized[9] > 45) {
            break;
        }
       
        leftMotorForward(turnSpeed);
        rightMotorBackward(turnSpeed);
    }
   
   
    stopMotors();
    delay(50);
    break;

    case 'S':
      leftMotorForward(BaseSpeed);
      rightMotorForward(BaseSpeed);
      delay(90);
      break;
  }
}

// ==========================================
// MENU SYSTEM
// ==========================================

void handleMainMenu() {
  // UP button navigates selection cursor upward
  if (btnUp.isPressed()) {
    mainMenuIndex = (mainMenuIndex - 1 + MAIN_MENU_COUNT) % MAIN_MENU_COUNT;
    needRedraw = true;
  }
  // DOWN button navigates selection cursor downward
  if (btnDown.isPressed()) {
    mainMenuIndex = (mainMenuIndex + 1) % MAIN_MENU_COUNT;
    needRedraw = true;
  }
  // SELECT button activates highlighted option
  if (btnSelect.isPressed()) {
    switch (mainMenuIndex) {
      case 0: currentState = STATE_RUN; break;
      case 1: currentState = STATE_CALIBRATE; break;
      case 2: currentState = STATE_PID_MENU; pidMenuIndex = 0; break;
      case 3: currentState = STATE_SPEED_MENU; speedMenuIndex = 0; break;
      case 4: currentState = STATE_ADV_MENU; break;
      case 5: currentState = STATE_SENSOR_DATA; break;
    }
    needRedraw = true;
    return;
  }

  // Renders main UI options
  if (needRedraw) {
    oled.clear();
    oled.setCursor(0, 0); oled.print("--- LFR PRO ENGINE ---");
    for (int i = 0; i < MAIN_MENU_COUNT; i++) {
      oled.setCursor(0, i + 2);
      oled.print(i == mainMenuIndex ? "> " : " "); // Renders selector arrow cursor
      oled.print(mainMenuItems[i]);
    }
    needRedraw = false;
  }
}

void handlePidMenu() {
  // Increases active PID constant on UP press
  if (btnUp.isPressed()) {
    if (pidMenuIndex == 0) Kp += 0.05;
    else if (pidMenuIndex == 1) Ki += 0.01;
    else if (pidMenuIndex == 2) Kd += 0.05;
    needRedraw = true;
  }
  // Decreases active PID constant on DOWN press
  if (btnDown.isPressed()) {
    if (pidMenuIndex == 0) Kp = max(0.00f, Kp - 0.05f);
    else if (pidMenuIndex == 1) Ki = max(0.00f, Ki - 0.01f);
    else if (pidMenuIndex == 2) Kd = max(0.00f, Kd - 0.05f);
    needRedraw = true;
  }
  // SELECT toggles between Kp, Ki, Kd and Save fields
  if (btnSelect.isPressed()) {
    pidMenuIndex = (pidMenuIndex + 1) % 4;
    if (pidMenuIndex == 3) { // Saves changes on selecting field index 3
      saveEEPROM();
      oled.clear(); oled.setCursor(0, 3); oled.print(" PID Saved!");
      delay(800); pidMenuIndex = 0;
    }
    needRedraw = true;
  }
  if (btnBack.isPressed()) { currentState = STATE_MAIN_MENU; needRedraw = true; return; }

  // Displays PID screen data
  if (needRedraw) {
    oled.clear();
    oled.setCursor(0, 0); oled.print("--- PID TUNING ---");
    oled.setCursor(0, 2); oled.print(pidMenuIndex == 0 ? "> " : " "); oled.print("Kp: "); oled.print(Kp, 2);
    oled.setCursor(0, 3); oled.print(pidMenuIndex == 1 ? "> " : " "); oled.print("Ki: "); oled.print(Ki, 2);
    oled.setCursor(0, 4); oled.print(pidMenuIndex == 2 ? "> " : " "); oled.print("Kd: "); oled.print(Kd, 2);
    oled.setCursor(0, 6); oled.print(pidMenuIndex == 3 ? "> [ SAVE & EXIT ]" : " [ SAVE & EXIT ]");
    needRedraw = false;
  }
}

void handleSpeedMenu() {
  // Increases highlighted speed variable on UP press
  if (btnUp.isPressed()) {
    if (speedMenuIndex == 0) BaseSpeed = min(255, BaseSpeed + 5);
    else if (speedMenuIndex == 1) MaxSpeed = min(255, MaxSpeed + 5);
    needRedraw = true;
  }
  // Decreases highlighted speed variable on DOWN press
  if (btnDown.isPressed()) {
    if (speedMenuIndex == 0) BaseSpeed = max(10, BaseSpeed - 5);
    else if (speedMenuIndex == 1) MaxSpeed = max(10, MaxSpeed - 5);
    needRedraw = true;
  }
  // SELECT steps cursor through parameters and saves
  if (btnSelect.isPressed()) {
    speedMenuIndex = (speedMenuIndex + 1) % 3;
    if (speedMenuIndex == 2) { // Action step to commit parameters to EEPROM
      saveEEPROM();
      oled.clear(); oled.setCursor(0, 3); oled.print(" Speeds Saved!");
      delay(800); speedMenuIndex = 0;
    }
    needRedraw = true;
  }
  if (btnBack.isPressed()) { currentState = STATE_MAIN_MENU; needRedraw = true; return; }

  // Displays Speed Tuning UI elements
  if (needRedraw) {
    oled.clear();
    oled.setCursor(0, 0); oled.print("--- SPEED TUNING ---");
    oled.setCursor(0, 2); oled.print(speedMenuIndex == 0 ? "> " : " "); oled.print("Base Speed : "); oled.print(BaseSpeed);
    oled.setCursor(0, 4); oled.print(speedMenuIndex == 1 ? "> " : " "); oled.print("Max Speed : "); oled.print(MaxSpeed);
    oled.setCursor(0, 6); oled.print(speedMenuIndex == 2 ? "> [ SAVE & EXIT ]" : " [ SAVE & EXIT ]");
    needRedraw = false;
  }
}

void handleAdvMenu() {
  // Toggles operational run mode option
  if (btnUp.isPressed() || btnDown.isPressed()) {
    int m = (int)currentRunMode;
    m = (m + 1) % 3;
    currentRunMode = (RunMode)m;
    needRedraw = true;
  }
  if (btnSelect.isPressed() || btnBack.isPressed()) {
    currentState = STATE_MAIN_MENU;
    needRedraw = true;
    return;
  }

  // Renders Advanced Settings UI framework
  if (needRedraw) {
    oled.clear();
    oled.setCursor(0, 0); oled.print("-- COMPETITION MODE --");
    oled.setCursor(0, 2); oled.print("Mode: ");
    if (currentRunMode == MODE_NORMAL_PID) oled.print("Obstacle Track");
    else if (currentRunMode == MODE_MAZE_DRY_RUN) oled.print("Maze Dry Run");
    else oled.print("Maze Fast Run");

    oled.setCursor(0, 4); oled.print("Path: "); oled.print(pathLength > 0 ? path : "Empty");
    oled.setCursor(0, 6); oled.print("Press BACK to Return");
    needRedraw = false;
  }
}

void handleSensorData() {
  if (btnBack.isPressed()) { currentState = STATE_MAIN_MENU; needRedraw = true; return; }

  // Draw initial layout frame
  if (needRedraw) {
    oled.clear();
    oled.setCursor(0, 0); oled.print("SENSORS (0-9 Scale)");
    oled.setCursor(0, 2); oled.print("0-7 : ");
    oled.setCursor(0, 4); oled.print("8-15: ");
    oled.setCursor(0, 7); oled.print("Press BACK to return");
    needRedraw = false;
  }

  // Non-blocking screen update loop running every 90 milliseconds
  if (millis() - lastSensorUpdate > 90) {
    lastSensorUpdate = millis();
    readSensor();
    normalizeSensors();

    // Displays normalized sensor values 0 through 7 (scaled 0-9)
    oled.setCursor(36, 2);
    for (int i = 0; i < 8; i++) { oled.print(normalized[i] / 10); oled.print(" "); }

    // Displays normalized sensor values 8 through 15 (scaled 0-9)
    oled.setCursor(36, 4);
    for (int i = 8; i < 16; i++) { oled.print(normalized[i] / 10); oled.print(" "); }
  }
}

void handleCalibrate() {
  oled.clear();
  oled.setCursor(0, 2); oled.print(" CALIBRATING...");
  oled.setCursor(0, 4); oled.print(" Rotating Robot ");

  // Resets calibration min/max limits
  for (int i = 0; i < 16; i++) { minValue[i] = 1023; maxValue[i] = 0; }

  // Rotates robot in place to expose sensors to full track surface variations
  leftMotorForward(CalibSpeed);
  rightMotorBackward(CalibSpeed);

  unsigned long startTime = millis();
  // Samples min and max values over a 3.5-second rotation window
  while (millis() - startTime < 3500) {
    readSensor();
    for (int j = 0; j < 16; j++) {
      if (arrayReading[j] < minValue[j]) minValue[j] = arrayReading[j];
      if (arrayReading[j] > maxValue[j]) maxValue[j] = arrayReading[j];
    }
  }

  stopMotors();       // Halts motors post-calibration
  calibrated = true;  // Sets ready state flag
  saveEEPROM();       // Writes new calibration profile to flash storage

  oled.clear(); oled.setCursor(0, 3); oled.print(" Calibration Done!");
  delay(1200);
  currentState = STATE_MAIN_MENU;
  needRedraw = true;
}

void readSensor() {
  // Multiplexes all 16 analog channels sequentially using S0-S3 pin address controls
  for (int i = 0; i < 16; i++) {
    digitalWrite(S0, i & 0x01);         // Address bit 0
    digitalWrite(S1, (i >> 1) & 0x01);  // Address bit 1
    digitalWrite(S2, (i >> 2) & 0x01);  // Address bit 2
    digitalWrite(S3, (i >> 3) & 0x01);  // Address bit 3
    arrayReading[i] = analogRead(MUX_SIG); // Reads selected analog channel
  }
}

void loadEEPROM() {
  EMemory data;
  EEPROM.get(EEPROM_ADDRESS, data); // Fetches EEPROM payload into local memory struct

  // Verifies stored key against validation constant 8802
  if (data.key == 8802) {
    for (int i = 0; i < 16; i++) {
      minValue[i] = data.MIN[i];
      maxValue[i] = data.MAX[i];
    }
    Kp = data.Kp; Ki = data.Ki; Kd = data.Kd;
    BaseSpeed = data.BaseSpeed; MaxSpeed = data.MaxSpeed;
    pathLength = data.pathLength;
    strcpy(path, data.path);
    calibrated = true; // Sets validity flag true if signature matches
  } else {
    calibrated = false; // Invalidates setup if non-initialized EEPROM is found
  }
}

void saveEEPROM() {
  EMemory data;
  // Copies runtime array calibrations into EEPROM layout structure
  for (int i = 0; i < 16; i++) {
    data.MIN[i] = minValue[i];
    data.MAX[i] = maxValue[i];
  }
  data.Kp = Kp; data.Ki = Ki; data.Kd = Kd;
  data.BaseSpeed = BaseSpeed; data.MaxSpeed = MaxSpeed;
  data.pathLength = pathLength;
  strcpy(data.path, path);
  data.key = 8802; // Attaches structure validation key

  EEPROM.put(EEPROM_ADDRESS, data); // Commits entire data structure to EEPROM
}

void leftMotorForward(int speed) {
  analogWrite(PWMA, speed);  // Sets Left Motor PWM speed
  digitalWrite(AIN1, LOW);  // Left Motor Direction bit 1 set HIGH
  digitalWrite(AIN2, HIGH);   // Left Motor Direction bit 2 set LOW
}

void rightMotorForward(int speed) {
  analogWrite(PWMB, speed);  // Sets Right Motor PWM speed
  digitalWrite(BIN1, HIGH);  // Right Motor Direction bit 1 set HIGH
  digitalWrite(BIN2, LOW);   // Right Motor Direction bit 2 set LOW
}

void leftMotorBackward(int speed) {
  analogWrite(PWMA, speed);  // Sets Left Motor PWM speed
  digitalWrite(AIN1, HIGH);   // Left Motor Direction bit 1 set LOW
  digitalWrite(AIN2, LOW);  // Left Motor Direction bit 2 set HIGH
}

void rightMotorBackward(int speed) {
  analogWrite(PWMB, speed);  // Sets Right Motor PWM speed
  digitalWrite(BIN1, LOW);   // Right Motor Direction bit 1 set LOW
  digitalWrite(BIN2, HIGH);  // Right Motor Direction bit 2 set HIGH
}

void stopMotors() {
  analogWrite(PWMA, 0); analogWrite(PWMB, 0); // Kills PWM signals
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW); // Pulls H-Bridge pins LOW
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); // Pulls H-Bridge pins LOW
}
