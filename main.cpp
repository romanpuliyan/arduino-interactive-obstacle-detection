#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <IRremote.hpp>
#include <EEPROM.h>

#define ECHO_PIN 2
#define TRIGGER_PIN 4

#define WARNING_LED_PIN 11
#define ERROR_LED_PIN 12
#define LIGHT_LED_PIN 10

#define BUTTON_PIN 8
#define IR_RECEIVE_PIN 5
#define PHOTORESISTOR_PIN A0

#define IR_BUTTON_1 69
#define IR_BUTTON_2 70
#define IR_BUTTON_3 71
#define IR_BUTTON_OFF 25 // 0
#define IR_BUTTON_OK 28 // OK
#define IR_BUTTON_UP 24
#define IR_BUTTON_DOWN 82

// distance unit
#define DISTANCE_UNIT_CM 0
#define DISTANCE_UNIT_IN 1
#define CM_TO_INCHES 0.393701
#define EEPROM_ADDRESS_DISTANCE_UNIT 50

// lcd mode
#define LCD_MODE_DISTANCE 0
#define LCD_MODE_SETTINGS 1
#define LCD_MODE_LUMINOSITY 2

// photoresistor
#define PHOTORESISTOR_MIN 50
#define PHOTORESISTOR_MAX 840
#define MAX_PWM_VALUE 255

const float LOCK_DISTANCE = 10.0; // cm
const float WARNING_DISTANCE = 50.0; // cm

// ultrasonic
unsigned long lastTimeUltrasonicTrigger = millis();
unsigned long ultrasonicTriggerDelay = 60;

volatile unsigned long pulseInTimeBegin;
volatile unsigned long pulseInTimeEnd;
volatile bool newDistanceAvailable = false;

const double ULTRASONIC_MAX_RANGE_CM = 400.0;
double previousDistance = ULTRASONIC_MAX_RANGE_CM;

// warning LED
unsigned long lastTimeWarningLedBlinked = millis(); 
unsigned long warningLedDelay = 500;
byte warningLedState = LOW;
const int WARNING_LED_MAX_DELAY = 1600;

// error LED
unsigned long lastTimeErrorLedBlinked = millis();
unsigned long errorLedDelay = 300;
byte errorLedState = LOW; 

// photoresistor
unsigned long lastTimeReadLuminosity = millis();
unsigned long readLuminosityDelay = 100;

// push button
unsigned long lastTimeButtonChanged = millis();
unsigned long buttonDebounceDelay = 500;
byte buttonState;

// lcd
LiquidCrystal_I2C lcd(0x27, 16, 2);
int lcdMode = LCD_MODE_DISTANCE;

bool isLocked = false;
int distanceUnit = DISTANCE_UNIT_CM;

void setup() 
{
  Serial.begin(115200);
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);
  lcd.init();
  lcd.backlight();
  
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIGGER_PIN, OUTPUT);
  pinMode(WARNING_LED_PIN, OUTPUT);
  pinMode(ERROR_LED_PIN, OUTPUT);
  pinMode(LIGHT_LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT);

  buttonState = digitalRead(BUTTON_PIN);

  distanceUnit = EEPROM.read(EEPROM_ADDRESS_DISTANCE_UNIT);
  if (distanceUnit == 255) {
    distanceUnit = DISTANCE_UNIT_CM;
  }
 
  attachInterrupt(
    digitalPinToInterrupt(ECHO_PIN),
    echoPinInterrupt,
    CHANGE
  );

  lcd.print("Initializing...");
  delay(1000);
  lcd.clear();
}

void loop() 
{
  unsigned long timeNow = millis();

  if (isLocked == true) {
    if ((timeNow - lastTimeErrorLedBlinked) > errorLedDelay) {
      lastTimeErrorLedBlinked += errorLedDelay;
      toggleErrorLED();
      toggleWarningLED();
    }

    // push button debounce
    if ((timeNow - lastTimeButtonChanged) > buttonDebounceDelay) {
      byte newButtonState = digitalRead(BUTTON_PIN);
      if (newButtonState != buttonState) {
        lastTimeButtonChanged = timeNow;
        buttonState = newButtonState;

        // only when button released
        if (buttonState == LOW) {
          unlock();
        }
      }
    }
  }
  else {
    // warning yellow LED processing 
    if ((timeNow - lastTimeWarningLedBlinked) > warningLedDelay) {
      lastTimeWarningLedBlinked += warningLedDelay;
      toggleWarningLED();
    }
  }

  // remote control processing
  if (IrReceiver.decode()) {
    if (IrReceiver.decodedIRData.protocol != 0) {
      if (!(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
        uint16_t commandCode = IrReceiver.decodedIRData.command; 
        Serial.println(commandCode);
        handleIRCommand(commandCode);
      }
    }
    
    IrReceiver.resume();
  }

  // ultrasonic send pulse
  if ((timeNow - lastTimeUltrasonicTrigger) > ultrasonicTriggerDelay) {
    lastTimeUltrasonicTrigger += ultrasonicTriggerDelay;

    triggerUltrasonicSensor();
  }

  // ultrasonic process distance changed
  if (newDistanceAvailable == true) {
    newDistanceAvailable = false;
    double distance = getUltrasonicDistance();
    setWarningLedBlinkRateFromDistance(distance);
    printDistanceOnLCD(distance);

    if (distance < LOCK_DISTANCE) {
      lock();
    }
  }

  // luminosity update
  if ((timeNow - lastTimeReadLuminosity) > readLuminosityDelay) {
    lastTimeReadLuminosity += readLuminosityDelay;
    int luminosity = analogRead(PHOTORESISTOR_PIN);

    setLightLEDFromLuminosity(luminosity);
    printLuminosityOnLCD(luminosity);
  }
}

void triggerUltrasonicSensor()
{
  // clear ultrasonic state
  digitalWrite(TRIGGER_PIN, LOW);
  delayMicroseconds(2);

  // send pulse
  digitalWrite(TRIGGER_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIGGER_PIN, LOW);
}

double getUltrasonicDistance()
{
  unsigned long beginCopy, endCopy;

  noInterrupts();
  beginCopy = pulseInTimeBegin;
  endCopy = pulseInTimeEnd;
  interrupts();

  if (endCopy <= beginCopy) {
    return previousDistance; // Ignore invalid/0 readings
  }

  double durationMicros = endCopy - beginCopy;

  // convert time in microseconds to centimeters
  double distance = durationMicros / 58.0;
  if (distance > ULTRASONIC_MAX_RANGE_CM || distance <= 0) {
    return previousDistance;
  }

  // complementary filter
  distance = (previousDistance * 0.6) + (distance * 0.4);
  previousDistance = distance;

  return distance;
}

void echoPinInterrupt()
{
  if (digitalRead(ECHO_PIN) == HIGH) { // pulse read started
    pulseInTimeBegin = micros();
  }
  else { // pulse read stopped
    pulseInTimeEnd = micros();
    newDistanceAvailable = true;
  }
}

void toggleWarningLED()
{
  warningLedState = (warningLedState == HIGH) ? LOW : HIGH;
  digitalWrite(WARNING_LED_PIN, warningLedState);
}

void toggleErrorLED()
{
  errorLedState = (errorLedState == HIGH) ? LOW : HIGH;
  digitalWrite(ERROR_LED_PIN, errorLedState);
}

void setWarningLedBlinkRateFromDistance(double distance)
{
  warningLedDelay = map(
    distance,
    0,
    ULTRASONIC_MAX_RANGE_CM,
    0,
    WARNING_LED_MAX_DELAY
  );
}

void printDistanceOnLCD(double distance)
{
  if (isLocked) {
    lcd.setCursor(0, 0);
    lcd.print("!!! Obstacle !!!");
    lcd.print(getExtraSpaces());
    lcd.setCursor(0, 1);
    lcd.print("Press to unlock.");
    lcd.print(getExtraSpaces());
  }
  else if (lcdMode == LCD_MODE_DISTANCE) {
    lcd.setCursor(0, 0);
    lcd.print("Dist: ");

    if (distanceUnit == DISTANCE_UNIT_IN) {
      lcd.print(distance * CM_TO_INCHES);
      lcd.print(" in");
      lcd.print(getExtraSpaces());
    }
    else {
      lcd.print(distance);
      lcd.print(" cm");
      lcd.print(getExtraSpaces());
    }
    
    lcd.setCursor(0, 1);
    if (distance > WARNING_DISTANCE) {
      lcd.print("No obstacle.");
      lcd.print(getExtraSpaces());
    }
    else {
      lcd.print("!! Warning !!");
      lcd.print(getExtraSpaces());
    }
  }
}

String getExtraSpaces()
{
  // 16 spaces
  return "                ";
}

void toggleLCDScreen(bool next)
{
  switch (lcdMode) {
    case LCD_MODE_DISTANCE:
      lcdMode = (next) ? LCD_MODE_SETTINGS : LCD_MODE_LUMINOSITY;
      break;
    case LCD_MODE_SETTINGS:
      lcdMode = (next) ? LCD_MODE_LUMINOSITY : LCD_MODE_DISTANCE;
      break;
    case LCD_MODE_LUMINOSITY:
      lcdMode = (next) ? LCD_MODE_DISTANCE : LCD_MODE_SETTINGS;
      break;
    default:
      lcdMode = LCD_MODE_DISTANCE;
  }

  lcd.clear();

  if (lcdMode == LCD_MODE_SETTINGS) {
    lcd.setCursor(0, 0);
    lcd.print("Press on OFF to");
    lcd.print(getExtraSpaces());
    lcd.setCursor(0, 1);
    lcd.print("Reset settings:");
    lcd.print(getExtraSpaces());
  }
}

void resetSettingsToDefault()
{
  if (lcdMode == LCD_MODE_SETTINGS) {
    distanceUnit = DISTANCE_UNIT_CM;
    EEPROM.write(EEPROM_ADDRESS_DISTANCE_UNIT, distanceUnit);
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Settings have");
    lcd.setCursor(0, 1);
    lcd.print("been reset.");
  }
}

void handleIRCommand(uint16_t command)
{
  switch (command) {
    case IR_BUTTON_OK:
      unlock();
      break;
    case IR_BUTTON_OFF:
      resetSettingsToDefault();
      break;
    case IR_BUTTON_1:
      toggleDistanceUnit();
      break;
    case IR_BUTTON_UP:
      toggleLCDScreen(true);
      break;
    case IR_BUTTON_DOWN:
      toggleLCDScreen(false);
      break;
    default:
      return;
  }
}

void toggleDistanceUnit()
{
  if (distanceUnit == DISTANCE_UNIT_CM) {
    distanceUnit = DISTANCE_UNIT_IN;
  }
  else {
    distanceUnit = DISTANCE_UNIT_CM;
  }

  EEPROM.write(EEPROM_ADDRESS_DISTANCE_UNIT, distanceUnit);
}

void setLightLEDFromLuminosity(int luminosity)
{
  byte brightness = map(
    luminosity,
    PHOTORESISTOR_MAX,
    PHOTORESISTOR_MIN,
    0,
    MAX_PWM_VALUE
  );

  analogWrite(LIGHT_LED_PIN, brightness);
}

void printLuminosityOnLCD(int luminosity)
{
  if (!isLocked && lcdMode == LCD_MODE_LUMINOSITY) {
    lcd.setCursor(0, 0);
    lcd.print("Luminosity: ");
    lcd.print(luminosity);
    lcd.print(getExtraSpaces());
  }
}

void lock()
{
  if (isLocked == true) {
    return;
  }
  
  isLocked = true;
  warningLedState = LOW;
  errorLedState = LOW;
}

void unlock()
{
  if (isLocked == false) {
    return;
  }

  isLocked = false;
  errorLedState = LOW;
  digitalWrite(ERROR_LED_PIN, errorLedState);
  lcd.clear();
}
