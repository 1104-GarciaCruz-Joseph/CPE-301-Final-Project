#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <RTClib.h>
#include <DHT.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

RTC_DS1307 rtc;
bool rtcReady = false;

#define DHT_PIN 12
#define DHT_TYPE DHT11

DHT dht(DHT_PIN, DHT_TYPE);

// GPIO REGISTERS

volatile unsigned char *myDDRA  = (unsigned char *)0x0021;
volatile unsigned char *myPORTA = (unsigned char *)0x0022;
volatile unsigned char *myPINC  = (unsigned char *)0x0026;
volatile unsigned char *myDDRC  = (unsigned char *)0x0027;
volatile unsigned char *myPIND  = (unsigned char *)0x0029;
volatile unsigned char *myDDRD  = (unsigned char *)0x002A;
volatile unsigned char *myDDRE  = (unsigned char *)0x002D;
volatile unsigned char *myPORTE = (unsigned char *)0x002E;
volatile unsigned char *myDDRF  = (unsigned char *)0x0030;
volatile unsigned char *myDDRG  = (unsigned char *)0x0033;
volatile unsigned char *myPORTG = (unsigned char *)0x0034;

// TIMER 1 REGISTERS
volatile unsigned char *myTCCR1A = (unsigned char *)0x0080;
volatile unsigned char *myTCCR1B = (unsigned char *)0x0081;
volatile unsigned char *myTCCR1C = (unsigned char *)0x0082;
volatile unsigned int  *myTCNT1  = (unsigned int *)0x0084;
volatile unsigned int  *myOCR1A  = (unsigned int *)0x0088;
volatile unsigned char *myTIMSK1 = (unsigned char *)0x006F;
volatile unsigned char *myTIFR1  = (unsigned char *)0x0036;

// TIMER 3 REGISTERS
volatile unsigned char *myTCCR3A = (unsigned char *)0x0090;
volatile unsigned char *myTCCR3B = (unsigned char *)0x0091;
volatile unsigned int  *myOCR3B  = (unsigned int *)0x009A;

// ADC REGISTERS
volatile unsigned char *myADMUX    = (unsigned char *)0x007C;
volatile unsigned char *myADCSRB   = (unsigned char *)0x007B;
volatile unsigned char *myADCSRA   = (unsigned char *)0x007A;
volatile unsigned int  *myADC_DATA = (unsigned int *)0x0078;

// UART REGISTERS
volatile unsigned char *myUCSR0A = (unsigned char *)0x00C0;
volatile unsigned char *myUCSR0B = (unsigned char *)0x00C1;
volatile unsigned char *myUCSR0C = (unsigned char *)0x00C2;
volatile unsigned int  *myUBRR0  = (unsigned int *)0x00C4;
volatile unsigned char *myUDR0   = (unsigned char *)0x00C6;

// INTERRUPT REGISTERS
volatile unsigned char *myEICRA = (unsigned char *)0x0069;
volatile unsigned char *myEIMSK = (unsigned char *)0x003D;
volatile unsigned char *myEIFR  = (unsigned char *)0x003C;

volatile unsigned char *mySREG = (unsigned char *)0x005F;



#define RDA 0x80
#define TBE 0x20

#define STBY_BIT 0x08
#define AI1_BIT  0x20
#define AI2_BIT  0x20
#define PWMA_BIT 0x10

#define POT_CHANNEL 0

#define GREEN_LED_BIT  0x80
#define YELLOW_LED_BIT 0x20
#define RED_LED_BIT    0x08
#define OFF_LED_BIT    0x02

#define LED_MASK (GREEN_LED_BIT | YELLOW_LED_BIT | RED_LED_BIT | OFF_LED_BIT)

#define BUTTON_ON_BIT    0x08
#define BUTTON_OFF_BIT   0x04
#define BUTTON_RESET_BIT 0x10

const float FAN_ON_TEMP = 30.0;
const float FAN_OFF_TEMP = 28.0;

const unsigned long SENSOR_INTERVAL = 2000;
const unsigned long DEBOUNCE_DELAY = 30;
const unsigned long MESSAGE_DELAY = 1000;

const unsigned long IDLE_LED_PERIOD = 60000;
const unsigned long IDLE_LED_OFF_DURATION = 200;


enum SystemState {
  SYSTEM_OFF,
  SYSTEM_IDLE,
  SYSTEM_ACTIVE,
  SYSTEM_ERROR
};

SystemState currentState = SYSTEM_OFF;


struct Button {
  volatile unsigned char *pinReg;
  unsigned char mask;
  bool lastReading;
  bool stableState;
  unsigned long lastChange;
};

Button offButton = {
  myPINC, BUTTON_OFF_BIT, false, false, 0
};

Button resetButton = {
  myPINC, BUTTON_RESET_BIT, false, false, 0
};

float temperature = NAN;
float humidity = NAN;

unsigned long lastSensorRead = 0;
unsigned long idleStateStartMillis = 0;

bool displayReady = false;
bool fanIsOn = false;

int adcValue = 0;
int fanPWM = 0;
int fanSpeedPercent = 0;

volatile unsigned long ms_ticks = 0;

ISR(TIMER1_COMPA_vect) {
  ms_ticks++;
}

void timer1_init() {
  *myTCCR1A = 0x00;
  *myTCCR1B = 0x00;
  *myTCCR1C = 0x00;
  *myTCNT1 = 0x0000;
  *myOCR1A = 249;
  *myTIFR1 = 0x02;
  *myTIMSK1 |= 0x02;
  *myTCCR1B = 0x08 | 0x02 | 0x01;
}

unsigned long my_millis() {
  unsigned char savedStatus = *mySREG;
  *mySREG &= ~0x80;
  unsigned long currentTime = ms_ticks;
  *mySREG = savedStatus;
  return currentTime;
}

void my_delay(unsigned long ms) {
  unsigned long startTime = my_millis();
  while (my_millis() - startTime < ms);
}

void timer3_pwm_init() {
  *myTCCR3A = 0x20 | 0x01;
  *myTCCR3B = 0x02 | 0x01;
  *myOCR3B = 0;
}

void adc_init() {
  *myADMUX = 0x40;
  *myADCSRA = 0x80 | 0x04 | 0x02 | 0x01;
  *myADCSRB &= ~0x08;
  *myADCSRA |= 0x40;

  while (*myADCSRA & 0x40);
  unsigned int unusedValue = *myADC_DATA;
  (void)unusedValue;
}

int adc_read(unsigned char channel) {
  *myADMUX = 0x40 | (channel & 0x07);
  *myADCSRB &= ~0x08;
  *myADCSRA |= 0x40;

  while (*myADCSRA & 0x40);

  return *myADC_DATA & 0x03FF;
}

void U0init(unsigned long U0baud){
  unsigned long FCPU = 16000000;
  unsigned int tbaud;

  tbaud = (FCPU / 16 / U0baud - 1);

  *myUCSR0A = 0x20;
  *myUCSR0B = 0x18;
  *myUCSR0C = 0x06;
  *myUBRR0 = tbaud;
}

void U0putchar(unsigned char U0pdata){
  while ((*myUCSR0A & TBE) == 0);

  *myUDR0 = U0pdata;
}

void uart_print(const char *message) {
  while (*message) {
    U0putchar(*message++);
  }
}

void uart_println(const char *message) {
  uart_print(message);

  U0putchar('\r');
  U0putchar('\n');
}

void uart_print_float(float value) {
  char buffer[16];
  dtostrf(value, 1, 2, buffer);
  uart_print(buffer);
}


// ON Button Interrput
volatile bool onEdgeFlag = false;
volatile unsigned long onEdgeTime = 0;

ISR(INT3_vect) {

  onEdgeTime = ms_ticks;
  onEdgeFlag = true;
}

void onButton_interrupt_init() {
  *myEICRA |= 0xC0;
  *myEIFR = 0x08;
  *myEIMSK |= 0x08;
}

bool onButtonPressed() {
  bool pressed = false;
  unsigned char savedStatus = *mySREG;
  *mySREG &= ~0x80;
  if (onEdgeFlag &&
      (ms_ticks - onEdgeTime >= DEBOUNCE_DELAY)) {
    onEdgeFlag = false;
    pressed = ((*myPIND & BUTTON_ON_BIT) != 0);
  }
  *mySREG = savedStatus;

  return pressed;
}

//Button Debouceing 

bool buttonPressed(Button &button) {
  bool reading = ((*button.pinReg & button.mask) != 0);

  if (reading != button.lastReading) {
    button.lastChange = my_millis();
    button.lastReading = reading;
  }

  if (my_millis() - button.lastChange >= DEBOUNCE_DELAY) {
    if (reading != button.stableState) {
      button.stableState = reading;
      if (button.stableState == true) {
        return true;
      }
    }
  }

  return false;
}

// time logging

void printTimestamp() {
  if (!rtcReady) {
    uart_print("[RTC unavailable] ");
    return;
  }

  DateTime now = rtc.now();

  char timestamp[25];

  snprintf(timestamp, sizeof(timestamp),
           "%04d-%02d-%02d %02d:%02d:%02d",
           now.year(), now.month(), now.day(),
           now.hour(), now.minute(), now.second());

  uart_print("[");
  uart_print(timestamp);
  uart_print("] ");
}

void logEvent(const char *message) {
  printTimestamp();
  uart_println(message);
}

// OLED messages

void showSystemMessage(const char *message) {
  if (!displayReady) return;
  display.ssd1306_command(SSD1306_DISPLAYON);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 28);
  display.println(message);
  display.display();
}

// Fan speed

void updateFanSpeed() {
  adcValue = adc_read(POT_CHANNEL);
  fanPWM = (adcValue * 255L) / 1023;
  fanSpeedPercent = (adcValue * 100L) / 1023;
  *myOCR3B = fanPWM;
}

// Fan control

void fanOff() {
  *myOCR3B = 0;
  *myPORTE &= ~STBY_BIT;
  fanIsOn = false;
  fanPWM = 0;
  fanSpeedPercent = 0;
}

void fanOn() {
  *myPORTG |= AI1_BIT;
  *myPORTE &= ~AI2_BIT;
  *myPORTE |= STBY_BIT;
  fanIsOn = true;
  updateFanSpeed();
}

// LED status

void updateLEDs() {
  *myPORTA &= ~LED_MASK;
  switch (currentState) {
    case SYSTEM_OFF:
      *myPORTA |= OFF_LED_BIT;
      break;

    case SYSTEM_IDLE:
      *myPORTA |= YELLOW_LED_BIT;
      break;

    case SYSTEM_ACTIVE:
      *myPORTA |= GREEN_LED_BIT;
      break;

    case SYSTEM_ERROR:
      *myPORTA |= RED_LED_BIT;
      break;
  }
}

// IDE led blink

void updateIdleLedBlink() {
  if (currentState != SYSTEM_IDLE) return;
  unsigned long elapsed = my_millis() - idleStateStartMillis;
  unsigned long blinkPhase = elapsed % IDLE_LED_PERIOD;
  if (blinkPhase < (IDLE_LED_PERIOD - IDLE_LED_OFF_DURATION)) {
    *myPORTA |= YELLOW_LED_BIT;
  } else {
    *myPORTA &= ~YELLOW_LED_BIT;
  }
}

// OLED display

void updateDisplay() {
  if (!displayReady) return;
  display.ssd1306_command(SSD1306_DISPLAYON);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("System: ");
  switch (currentState) {
    case SYSTEM_OFF:
      display.println("OFF");
      break;

    case SYSTEM_IDLE:
      display.println("IDLE");
      break;

    case SYSTEM_ACTIVE:
      display.println("ACTIVE");
      break;

    case SYSTEM_ERROR:

      display.println("ERROR");
      display.println();
      display.println("Sensor/communication");
      display.println("failure.");
      display.println("Press RESET.");
      display.display();
      return;
  }

  display.println();

  if (currentState == SYSTEM_IDLE ||
      currentState == SYSTEM_ACTIVE) {
    display.print("Temperature: ");
    if (isnan(temperature)) {
      display.println("--");
    } else {
      display.print(temperature, 1);
      display.println(" C");
    }
    display.print("Humidity: ");

    if (isnan(humidity)) {
      display.println("--");
    } else {
      display.print(humidity, 1);
      display.println(" %");
    }

    if (currentState == SYSTEM_IDLE) {
      int potPercentage = (adcValue * 100L) / 1023;
      display.print("Pot: ");
      display.print(potPercentage);
      display.println("%");
    }

    display.print("Fan: ");
    if (currentState == SYSTEM_ACTIVE) {
      display.print(fanSpeedPercent);
      display.println("%");
    } else {
      display.println("OFF");
    }
  }

  display.display();
}

// System State Change

void changeState(SystemState newState) {
  if (currentState == newState) return;
  SystemState oldState = currentState;
  currentState = newState;
  if (currentState == SYSTEM_IDLE) {
    idleStateStartMillis = my_millis();
  }
  if (currentState == SYSTEM_ACTIVE) {
    if (!fanIsOn) {
      fanOn();
      logEvent("Fan ON");
    }
  } else {

    if (fanIsOn) {
      fanOff();
      logEvent("Fan OFF");

    } else {
      fanOff();
    }
  }

  updateLEDs();

  const char *stateNames[] = {
    "OFF", "IDLE", "ACTIVE", "ERROR"
  };

  char message[50];

  snprintf(message, sizeof(message),
           "State changed: %s -> %s",
           stateNames[oldState],
           stateNames[newState]);

  logEvent(message);

  updateDisplay();
}

// Error

void enterError(const char *reason) {
  logEvent(reason);
  temperature = NAN;
  humidity = NAN;
  changeState(SYSTEM_ERROR);
}

void initializeSensors() {
  dht.begin();
  temperature = NAN;
  humidity = NAN;
  lastSensorRead = my_millis();
}

// Sensor data

void readSensors() {

  float newTemperature = dht.readTemperature();
  float newHumidity = dht.readHumidity();

  if (isnan(newTemperature) || isnan(newHumidity)) {
    enterError("ERROR: Invalid DHT11 sensor reading");
    return;
  }

  temperature = newTemperature;
  humidity = newHumidity;

  printTimestamp();

  uart_print("Temperature: ");
  uart_print_float(temperature);

  uart_print(" C | Humidity: ");
  uart_print_float(humidity);

  uart_println(" %");

  if (currentState == SYSTEM_IDLE &&
      temperature >= FAN_ON_TEMP) {
    changeState(SYSTEM_ACTIVE);
  } else if (currentState == SYSTEM_ACTIVE &&
            temperature <= FAN_OFF_TEMP) {
    changeState(SYSTEM_IDLE);
  }

  updateDisplay();
}

// system start

void startSystem() {
  if (!rtcReady || !displayReady) {
    enterError("ERROR: RTC or OLED initialization failed");

    return;
  }

  showSystemMessage("STARTING UP...");
  my_delay(MESSAGE_DELAY);
  initializeSensors();
  changeState(SYSTEM_IDLE);
  updateDisplay();
  logEvent("System started");
}

// system shutdown

void shutdownSystem() {
  changeState(SYSTEM_OFF);
  temperature = NAN;
  humidity = NAN;
  updateDisplay();
  logEvent("System turned OFF");
}

// system reset

void resetSystem() {
  changeState(SYSTEM_IDLE);
  showSystemMessage("RESETTING...");
  my_delay(MESSAGE_DELAY);
  initializeSensors();
  temperature = NAN;
  humidity = NAN;
  updateDisplay();
  logEvent("System reset; sensor reinitialized");
}

// setup

void setup() {
  timer1_init();
  U0init(9600);

  adc_init();

  *myDDRD &= ~BUTTON_ON_BIT;
  *myDDRC &= ~(BUTTON_OFF_BIT | BUTTON_RESET_BIT);
  *myDDRF &= ~0x01;
  *myDDRA |= LED_MASK;

  *myDDRE |= STBY_BIT | AI2_BIT | PWMA_BIT;
  *myDDRG |= AI1_BIT;

  timer3_pwm_init();

  fanOff();

  onButton_interrupt_init();

  *mySREG |= 0x80;
  Wire.begin();

  displayReady = display.begin(
    SSD1306_SWITCHCAPVCC, OLED_ADDRESS
  );

  rtcReady = rtc.begin();

  if (rtcReady && !rtc.isrunning()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    logEvent("RTC time initialized");
  }

  updateLEDs();

  if (displayReady) {
    updateDisplay();
  }

  logEvent("System initialized; waiting for ON button");
}

void loop() {
  bool onPressed = onButtonPressed();
  bool offPressed = buttonPressed(offButton);
  bool resetPressed = buttonPressed(resetButton);

  if (offPressed) {
    shutdownSystem();
    return;
  }

  // ON starts system from OFF
  if (onPressed && currentState == SYSTEM_OFF) {

    startSystem();
  }

  if (resetPressed &&
      (currentState == SYSTEM_IDLE ||
       currentState == SYSTEM_ACTIVE ||
       currentState == SYSTEM_ERROR)) {

    resetSystem();
  }

  if (currentState == SYSTEM_IDLE ||
      currentState == SYSTEM_ACTIVE) {
    updateIdleLedBlink();
    if (currentState == SYSTEM_ACTIVE) {
      int previousSpeed = fanSpeedPercent;
      updateFanSpeed();
      if (fanSpeedPercent != previousSpeed) {
        updateDisplay();
      }
    }

    // Read temperature and humidity
    if (my_millis() - lastSensorRead >= SENSOR_INTERVAL) {

      lastSensorRead = my_millis();

      // Read ADC while IDLE 
      if (currentState == SYSTEM_IDLE) {
        adcValue = adc_read(POT_CHANNEL);
      }

      readSensors();
    }
  }
}
