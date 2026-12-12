/*
  Intelligent Parking Management System
  Arduino UNO + HC-SR04/SRF04 + 2 IR (buttons in Proteus) + SG90 + LCD16x2 via PCF8574

  Pins (match the Proteus schematic):
    D2  TRIG        D3  ECHO
    D4  IR Entry    D5  IR Exit      (active LOW, INPUT_PULLUP)
    D6  Green LED   D7  Red LED
    D9  Servo
    A4  SDA         A5  SCL          (PCF8574 at 0x20)

  Library needed: "LiquidCrystal I2C" by Frank de Brabander
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>

// ---------- Pins ----------
const uint8_t PIN_TRIG   = 2;
const uint8_t PIN_ECHO   = 3;
const uint8_t PIN_IR_IN  = 4;
const uint8_t PIN_IR_OUT = 5;
const uint8_t PIN_LED_G  = 6;
const uint8_t PIN_LED_R  = 7;
const uint8_t PIN_SERVO  = 9;

// ---------- Settings ----------
const uint8_t  CAPACITY        = 5;      // Cmax
const uint8_t  ANGLE_CLOSED    = 0;
const uint8_t  ANGLE_OPEN      = 90;
const uint8_t  LCD_ADDR        = 0x20;   // PCF8574 with A0=A1=A2=GND in Proteus
const unsigned long DEBOUNCE_MS      = 50;
const unsigned long PASS_TIMEOUT_MS  = 8000;  // max wait for the vehicle to clear the sensor
const unsigned long CLEAR_DELAY_MS   = 1000;  // keep barrier open after vehicle clears
const unsigned long MESSAGE_MS       = 2000;

// Set to true to also require the ultrasonic sensor to see a vehicle
// closer than NEAR_CM before opening the entry barrier.
const bool    USE_ULTRASONIC_CONFIRM = false;
const uint16_t NEAR_CM               = 100;

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
Servo barrier;

uint8_t available = CAPACITY;   // Cavailable, always 0..CAPACITY
int lastShown = -1;

// ---------- Helpers ----------
void printLine(uint8_t row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);   // pad to 16 chars to clear the line
  lcd.setCursor(0, row);
  lcd.print(buf);
}

long readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long t = pulseIn(PIN_ECHO, HIGH, 30000UL);   // timeout 30 ms
  if (t == 0) return -1;
  return (long)(t * 0.0343 / 2.0);
}

// Debounced "pressed" check (active LOW)
bool pressed(uint8_t pin) {
  if (digitalRead(pin) == LOW) {
    delay(DEBOUNCE_MS);
    return digitalRead(pin) == LOW;
  }
  return false;
}

void updateLeds() {
  digitalWrite(PIN_LED_G, available > 0 ? HIGH : LOW);
  digitalWrite(PIN_LED_R, available == 0 ? HIGH : LOW);
}

void showStatus() {
  char line1[17];
  if (available == 0) {
    printLine(0, "PARKING FULL");
    printLine(1, "ACCESS REFUSED");
  } else {
    snprintf(line1, sizeof(line1), "PLACES DISPO: %02u", available);
    printLine(0, line1);
    printLine(1, available == 1 ? "ENTER CAREFULLY" : "WELCOME");
  }
  updateLeds();
  lastShown = available;
}

void openBarrier()  { barrier.write(ANGLE_OPEN); }
void closeBarrier() { barrier.write(ANGLE_CLOSED); }

// Wait until the sensor is released (vehicle has passed). Returns false on timeout.
bool waitForClear(uint8_t pin) {
  unsigned long start = millis();
  while (digitalRead(pin) == LOW) {
    if (millis() - start > PASS_TIMEOUT_MS) return false;
  }
  delay(DEBOUNCE_MS);
  return true;
}

// ---------- Events ----------
void handleEntry() {
  if (available == 0) {                       // PARKING_FULL: refuse entry
    printLine(0, "PARKING FULL");
    printLine(1, "ACCESS REFUSED");
    waitForClear(PIN_IR_IN);
    delay(MESSAGE_MS);
    showStatus();
    return;
  }

  if (USE_ULTRASONIC_CONFIRM) {
    long d = readDistanceCm();
    if (d < 0 || d > NEAR_CM) {               // nothing close: ignore false trigger
      waitForClear(PIN_IR_IN);
      return;
    }
  }

  // VEHICLE_ENTERING
  printLine(0, "WELCOME");
  printLine(1, "PLEASE ENTER");
  openBarrier();
  bool passed = waitForClear(PIN_IR_IN);      // count only after the vehicle clears
  delay(CLEAR_DELAY_MS);
  closeBarrier();

  if (passed && available > 0) available--;   // one vehicle per validated passage
  showStatus();
}

void handleExit() {
  // VEHICLE_EXITING (always allowed, even when full)
  printLine(0, "VEHICLE EXIT");
  printLine(1, "THANK YOU");
  openBarrier();
  bool passed = waitForClear(PIN_IR_OUT);
  delay(CLEAR_DELAY_MS);
  closeBarrier();

  if (passed && available < CAPACITY) available++;
  showStatus();
}

// ---------- Arduino ----------
void setup() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_IR_IN, INPUT_PULLUP);
  pinMode(PIN_IR_OUT, INPUT_PULLUP);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);

  barrier.attach(PIN_SERVO);
  closeBarrier();

  lcd.init();
  lcd.backlight();      // harmless in Proteus (no backlight pin on LM016L)
  showStatus();
}

void loop() {
  if (pressed(PIN_IR_IN)) {
    handleEntry();
  } else if (pressed(PIN_IR_OUT)) {
    handleExit();
  }

  if (lastShown != available) showStatus();   // IDLE: keep display in sync
}
