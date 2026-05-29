#include <Arduino.h>
#include <SPI.h>
#include <AccelStepper.h>
//#include "AS5048A.cpp"

SPISettings encoderSettings(10000000, MSBFIRST, SPI_MODE1); //1Mhz to start for safety

// --- Command Definitions ---
#define CMD_READ    0x4000
#define REG_CLRERR  0x0001
#define REG_AGC     0x3FFD
#define REG_MAG     0x3FFE
#define REG_ANGLE   0x3FFF

// --- Pin Assignments
#define ENCODER_CS 10

#define JOINT1_PUL 24
#define JOINT1_DIR 25
#define JOINT1_ENA 26

AccelStepper motor1 = AccelStepper(motor1.DRIVER, JOINT1_PUL, JOINT1_DIR);

// --- Data Structure ---
struct EncoderData {
  uint16_t angleRaw;
  uint16_t magRaw;
  uint8_t agc;
  bool alarmLo; // Magnet too weak
  bool alarmHi; // Magnet too strong
  bool error;   // Communication or hardware fault
};

// put function declarations here:
uint16_t packCommand(uint16_t command);
EncoderData readEncoder(uint8_t csPin);
void handleSerialCommands();
float getFilteredAngle(int pin);
void updateMotorControl(float currentAngle, float dt);
void printTelemetry(float error, float currentAngle);

// --- Serial Buffer State ---
char serialBuffer[16]; // 16 bytes is plenty for a float like "180.55\n"
uint8_t serialIndex = 0;

// --- PID Tuning Parameters ---
float Kp = 50;
float Ki = 0.01;
float Kd = 0.0;

// --- System Constraints ---
const float DEADBAND = 0.2; // Degrees. If error is less than this, stop pulsing.
const int MIN_PULSE_DELAY = 300; // Microseconds (Max speed)
const int MAX_PULSE_DELAY = 4000; // Microseconds (Min speed)
unsigned long encoderTimer = 0;

// --- State Variables ---
float setpoint = 0; // Target angle
float integral = 0;
float lastError = 0;
uint32_t lastTime = 0;
uint32_t lastPulseTime = 0;

int currentPulseDelay = MAX_PULSE_DELAY;

void setup() {
  // put your setup code here, to run once:

  pinMode(23,OUTPUT);
  pinMode(22,OUTPUT);
  digitalWrite(23,LOW);
  digitalWrite(22,LOW);

  pinMode(ENCODER_CS, OUTPUT);
  digitalWrite(ENCODER_CS, HIGH);

  pinMode(JOINT1_PUL, OUTPUT);
  pinMode(JOINT1_DIR, OUTPUT);
  pinMode(JOINT1_ENA, OUTPUT);
  digitalWrite(JOINT1_ENA, LOW);

    //Accelstepper config (step/dir stepping)
  motor1.setMaxSpeed(20000);
  motor1.setSpeed(800); 
  motor1.setAcceleration(1000); 
  motor1.setEnablePin(JOINT1_ENA); //Pass the enable pin to the library
  motor1.setPinsInverted(false, false, true);
  motor1.setMinPulseWidth(5);
  motor1.enableOutputs(); //Enable motor current

  SPI.begin();
  Serial.begin(115200);
}

void loop() {
  // 1. Check for incoming overrides
  handleSerialCommands();

  // 2. Calculate global time delta
  uint32_t currentTime = micros();
  float dt = (currentTime - lastTime) / 1000000.0; 
  
  // 3. Update sensor telemetry
  float currentAngle = getFilteredAngle(ENCODER_CS);
  
  // 4. Compute control law and update motor setpoints
  updateMotorControl(currentAngle, dt);

  // 5. Execute hardware pulses (Must run every loop, unblocked)
  motor1.runSpeed();

  // 6. Push telemetry to the terminal
  float error = setpoint - currentAngle;
  printTelemetry(error, currentAngle);

  // 7. Cleanup
  lastTime = currentTime;
}

void handleSerialCommands() {
    // --- Non-Blocking Serial Command Listener ---
  while (Serial.available() > 0) {
    char c = Serial.read();
    
    // If we hit a newline or carriage return, the command is complete
    if (c == '\n' || c == '\r') {
      if (serialIndex > 0) {
        serialBuffer[serialIndex] = '\0'; // Null terminate the string
        
        // Convert string to float and update the global setpoint
        setpoint = atof(serialBuffer); 
        
        Serial.print(">>> SYSTEM OVERRIDE: New Setpoint = ");
        Serial.println(setpoint);
        
        serialIndex = 0; // Reset buffer for the next command
      }
    } 
    // Otherwise, keep appending characters to the buffer
    else if (serialIndex < 15) {
      serialBuffer[serialIndex] = c;
      serialIndex++;
    }
  }
}

float getFilteredAngle(int pin) {  
 // 1. Read Raw Sensor
  EncoderData waist = readEncoder(pin);
  float rawAngle = (waist.angleRaw * 360.0) / 16384.0;

  // 2. Calculate the Delta (Change since last loop)
  static float prevRawAngle = rawAngle; // Initialize first time
  float delta = rawAngle - prevRawAngle;

  // 3. Wrap the Delta (Fixes the 359 -> 0 flip)
  // If the sensor jumped from 359 to 1, the delta is -358. 
  // We add 360 to get a true physical delta of +2 degrees.
  if (delta > 180.0) delta -= 360.0;
  else if (delta < -180.0) delta += 360.0;

  // 4. Accumulate into an infinite multi-turn tracker
  static float continuousAngle = rawAngle; 
  continuousAngle += delta;
  prevRawAngle = rawAngle;

  // 5. The Safe Digital Flywheel
  // Because continuousAngle goes 358, 359, 360, 361... it never jumps.
  // We can safely EMA filter it to kill the 1-bit static.
  static float filteredAngle = continuousAngle;
  filteredAngle = (0.8 * filteredAngle) + (0.2 * continuousAngle);

  return filteredAngle;
}

void updateMotorControl(float currentAngle, float dt) {
  float error = setpoint - currentAngle;

  //The Deadband Check
  if (abs(error) <= DEADBAND) {
    integral = 0; // Prevent windup while resting
    // Do not pulse the motor

    digitalWrite(23,HIGH);
    digitalWrite(22, LOW);
    motor1.setSpeed(0);
    //motor1.stop();
    //motor1.disableOutputs();
  } else {
    // RUN THE PID MATH AND PULSE EXECUTION HERE
    digitalWrite(22,HIGH);
    digitalWrite(23, LOW);
    // 4. PID Math
    integral += (error * dt);
    float derivative = (error - lastError) / dt;
    float output = (Kp * error) + (Ki * integral) + (Kd * derivative);

    output = constrain(output, -20000, 20000);

    //motor1.enableOutputs();
    motor1.setSpeed(-output);
    
  }
  lastError = error;
}

void printTelemetry(float error, float currentAngle) {
    if (millis() - encoderTimer > 100) //125 ms will be able to make 8 readings in a sec which is enough for 60 RPM
  {
    Serial.print("Error: ");
    Serial.print(error);
    Serial.print(" | Angle: ");
    Serial.println(currentAngle);
    encoderTimer = millis(); //Reset timer
  }
}

// --- The "Flex" Parity Calculator ---
// Instead of a clunky 16-step for-loop, we use the GCC compiler's 
// built-in hardware parity counter. It is blisteringly fast.
uint16_t packCommand(uint16_t command) {
  command &= 0x7FFF; // Ensure bit 15 is clear
  uint16_t parity = __builtin_parity(command); // Returns 1 if odd number of 1s
  return command | (parity << 15); // Append even parity to bit 15
}

// --- The Main Read Function ---
EncoderData readEncoder(uint8_t csPin) {
  EncoderData data = {0, 0, 0, false, false, false}; // Initialize blank

  SPI.beginTransaction(encoderSettings);

  // 1. Send READ AGC 
  uint16_t cmdAGC = packCommand(CMD_READ | REG_AGC);
  digitalWrite(csPin, LOW); delayMicroseconds(1);
  SPI.transfer16(cmdAGC); // Discard response (it's from an unknown previous command)
  digitalWrite(csPin, HIGH); delayMicroseconds(1);

  // 2. Send READ MAG, Receive AGC
  uint16_t cmdMAG = packCommand(CMD_READ | REG_MAG);
  digitalWrite(csPin, LOW); delayMicroseconds(1);
  uint16_t respAGC = SPI.transfer16(cmdMAG);
  digitalWrite(csPin, HIGH); delayMicroseconds(1);

  // 3. Send READ ANGLE, Receive MAG
  uint16_t cmdANGLE = packCommand(CMD_READ | REG_ANGLE);
  digitalWrite(csPin, LOW); delayMicroseconds(1);
  uint16_t respMAG = SPI.transfer16(cmdANGLE);
  digitalWrite(csPin, HIGH); delayMicroseconds(1);

  // 4. Send NOP, Receive ANGLE
  uint16_t cmdNOP = 0x0000; // NOP requires no parity
  digitalWrite(csPin, LOW); delayMicroseconds(1);
  uint16_t respANGLE = SPI.transfer16(cmdNOP);
  digitalWrite(csPin, HIGH);

  SPI.endTransaction();

 // --- Error Handling (Verbose Diagnostic Mode) ---
  if ((respAGC & 0x4000) || (respMAG & 0x4000) || (respANGLE & 0x4000)) {
    Serial.println("========== KERNEL PANIC ==========");
    
    // 1. Identify which frame choked
    Serial.print("AGC Frame:   0x"); Serial.println(respAGC, HEX);
    Serial.print("MAG Frame:   0x"); Serial.println(respMAG, HEX);
    Serial.print("ANGLE Frame: 0x"); Serial.println(respANGLE, HEX);

    // 2. Fetch the actual Error Register
    uint16_t cmdCLR = packCommand(CMD_READ | REG_CLRERR);
    SPI.beginTransaction(encoderSettings);
    digitalWrite(csPin, LOW); delayMicroseconds(1);
    SPI.transfer16(cmdCLR); // Request the error register
    digitalWrite(csPin, HIGH); delayMicroseconds(1);

    digitalWrite(csPin, LOW); delayMicroseconds(1);
    uint16_t errorReg = SPI.transfer16(0x0000); // Read the response
    digitalWrite(csPin, HIGH);
    SPI.endTransaction();

    // 3. Unpack the Error Register
    Serial.print("Error Reg:   0x"); Serial.println(errorReg, HEX);
    if (errorReg & 0x0001) Serial.println("-> FAULT: Framing Error (CS or Clock timing out of sync)");
    if (errorReg & 0x0002) Serial.println("-> FAULT: Command Invalid (Sent bad data or bad parity)");
    if (errorReg & 0x0004) Serial.println("-> FAULT: Parity Error (Noise on the MISO line)");
    
    Serial.println("==================================");
    
    data.error = true;
    return data; 
  }

  // --- Data Parsing ---
  data.agc = respAGC & 0xFF;                  // Bottom 8 bits
  data.alarmLo = (respAGC >> 10) & 0x01;      // Bit 10
  data.alarmHi = (respAGC >> 11) & 0x01;      // Bit 11
  data.magRaw = respMAG & 0x3FFF;             // Bottom 14 bits
  data.angleRaw = respANGLE & 0x3FFF;         // Bottom 14 bits

  return data;
}