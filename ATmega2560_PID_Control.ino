/**
 * @file ATmega2560_PID_Control.ino
 * @brief Closed-loop PID speed controller for BLDC motor.
 * Reads setpoint from a potentiometer, calculates actual RPM 
 * via Hall sensor interrupts, and outputs speed commands.
 */

#include <PID_v1.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// -------- Pin Definitions --------
#define HALL_PIN 2
#define UNO_SPEED_UP   A0
#define UNO_SPEED_DOWN A1
#define POT_PIN A2     // Potentiometer for RPM setpoint

// -------- LCD Setup --------
LiquidCrystal_I2C lcd(0x27, 16, 2);

// -------- Global Variables --------
volatile unsigned long pulseCount = 0;
unsigned long lastRPMCalc = 0;
double rpm = 0, filteredRPM = 0, setpoint = 6000, output = 0;
const int pulsesPerRev = 1;

// -------- PID Constants --------
double Kp = 0.4, Ki = 0.15, Kd = 0.02;
PID speedPID(&filteredRPM, &output, &setpoint, Kp, Ki, Kd, DIRECT);

void setup() {
  Serial.begin(9600);

  // Initialize LCD
  lcd.begin();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("BLDC PID READY");
  delay(1000);
  lcd.clear();

  // Initialize Hardware Interrupts
  pinMode(HALL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), countPulse, FALLING);

  // Initialize Control Pins
  pinMode(UNO_SPEED_UP, OUTPUT);
  pinMode(UNO_SPEED_DOWN, OUTPUT);
  digitalWrite(UNO_SPEED_UP, HIGH);
  digitalWrite(UNO_SPEED_DOWN, HIGH);

  // Initialize PID
  speedPID.SetMode(AUTOMATIC);
  speedPID.SetOutputLimits(-5, 5);

  Serial.println("Mega Fast PID Ready...");
}

void loop() {
  // Read Potentiometer and map to Setpoint RPM (3200–6000)
  int potValue = analogRead(POT_PIN);
  setpoint = map(potValue, 0, 1023, 3200, 6000);

  unsigned long now = millis();
  
  // Calculate RPM every 100ms
  if (now - lastRPMCalc >= 100) {
    noInterrupts();
    unsigned long count = pulseCount;
    pulseCount = 0;
    interrupts();

    // Math: (count / 100ms) * 10 = counts/sec. counts/sec * 60 = counts/min. (10 * 60 = 600)
    double instRPM = (count * 600.0) / pulsesPerRev; 
    filteredRPM = 0.7 * filteredRPM + 0.3 * instRPM; // Low-pass filter

    // Compute PID and actuate
    speedPID.Compute();
    controlUNO(output);

    // Serial Debugging
    Serial.print("Set: ");
    Serial.print(setpoint);
    Serial.print(" | RPM: ");
    Serial.print(filteredRPM);
    Serial.print(" | Out: ");
    Serial.println(output);

    // Update LCD Display
    lcd.setCursor(0, 0);
    lcd.print("SET:");
    lcd.print(setpoint);
    lcd.print("   ");

    lcd.setCursor(0, 1);
    lcd.print("RPM:");
    lcd.print(filteredRPM);
    lcd.print("   ");

    lastRPMCalc = now;
  }
}

// -------- Interrupt Service Routine --------
void countPulse() {
  pulseCount++;
}

// -------- Actuation Logic --------
void controlUNO(double pidOut) {
  if (pidOut > 0.5) {
    digitalWrite(UNO_SPEED_UP, LOW);
    delay(10);
    digitalWrite(UNO_SPEED_UP, HIGH);
  } 
  else if (pidOut < -0.5) {
    digitalWrite(UNO_SPEED_DOWN, LOW);
    delay(10);
    digitalWrite(UNO_SPEED_DOWN, HIGH);
  }
}