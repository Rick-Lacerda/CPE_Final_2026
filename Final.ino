/*
  CPE 301 Embedded Systems Design - Final Project Part 3
  Smart Motorcycle Anti-Theft System
  Student: Henrique Araujo de Lacerda
*/

#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>

// ------------------------- Adjustable settings -------------------------
// With the LDR connected to +5 V and the 10 kOhm resistor to GND, more light
// produces a higher ADC count. A reading over 80 for 2 seconds starts ACTIVE.
// A zero or near-full-scale ADC reading held for 2 seconds enters ERROR.

const uint16_t LDR_LIGHT_THRESHOLD = 80; // Small amount of light is allowed.
const uint16_t LDR_CLEAR_THRESHOLD = 50; // Hysteresis for returning to safe.
const uint16_t LDR_FAULT_HIGH       = 1022;
const uint32_t ALARM_DURATION_MS    = 120000UL; // 2 minutes
const uint32_t SAMPLE_INTERVAL_MS   = 50UL;
const uint32_t REPORT_INTERVAL_MS   = 60000UL;  // LCD + sensor log once/minute
const uint32_t BUTTON_DEBOUNCE_MS   = 35UL;
const uint32_t LIGHT_CONFIRMATION_MS = 2000UL;
const uint32_t SENSOR_FAULT_CONFIRMATION_MS = 2000UL;
const uint32_t ACTIVE_SIREN_INTERVAL_MS = 400UL;

// Mega 2560 pins are mapped directly to AVR port bits.
const uint8_t LED_MASK = _BV(PA7) | _BV(PA5) | _BV(PA3) | _BV(PA1);
const uint8_t OFF_LED_BIT    = PA7; // D29
const uint8_t IDLE_LED_BIT   = PA5; // D27
const uint8_t ACTIVE_LED_BIT = PA3; // D25
const uint8_t ERROR_LED_BIT  = PA1; // D23

const uint8_t TILT_BIT  = PE3; // D5, active low
const uint8_t START_BIT = PE4; // D2 / INT4, active low
const uint8_t RESET_BIT = PE5; // D3, active low
const uint8_t OFF_BIT   = PG5; // D4, active low
const uint8_t BUZZER_BIT = PH5; // D8 / OC4C

// LCD control/data lines occupy PC2..PC7 (Mega digital pins D30..D35).
const uint8_t LCD_RS = PC7;
const uint8_t LCD_E  = PC6;
const uint8_t LCD_D4 = PC5;
const uint8_t LCD_D5 = PC4;
const uint8_t LCD_D6 = PC3;
const uint8_t LCD_D7 = PC2;
const uint8_t LCD_MASK = _BV(LCD_RS) | _BV(LCD_E) | _BV(LCD_D4) |
                         _BV(LCD_D5) | _BV(LCD_D6) | _BV(LCD_D7);
const uint8_t LCD_DATA_MASK = _BV(LCD_D4) | _BV(LCD_D5) |
                              _BV(LCD_D6) | _BV(LCD_D7);

enum SystemState : uint8_t { STATE_OFF, STATE_IDLE, STATE_ACTIVE, STATE_ERROR };
volatile SystemState systemState = STATE_OFF;
volatile bool startInterruptPending = false;

struct ButtonDebouncer {
  bool rawHigh;
  bool stableHigh;
  uint32_t changedAt;
};

ButtonDebouncer startButton;
ButtonDebouncer resetButton;
ButtonDebouncer offButton;

uint16_t ldrReading = 0;
bool tiltDetected = false;
bool ldrFault = false;
bool sensorFaultTiming = false;
uint32_t sensorFaultStartedAt = 0;
bool lightTiming = false;
uint32_t lightDetectedStartedAt = 0;
uint32_t lastSampleAt = 0;
uint32_t lastReportAt = 0;
uint32_t activeStartedAt = 0;
uint32_t lastBlinkAt = 0;
uint32_t lastSirenChangeAt = 0;
bool activeLedOn = false;
bool sirenHighTone = false;
bool alarmSounding = false;
bool firstSensorDisplayPending = false;

// ------------------------- Forward declarations ------------------------
void enterState(SystemState nextState);
void logEvent(const char *message);
void updateDisplay();

// The ISR only posts a flag. The main loop performs all state work.
void startButtonISR() {
  if (systemState == STATE_OFF) {
    startInterruptPending = true;
  }
}

// ------------------------- USART0 serial logging -----------------------
void uart0Begin() {
  // 16 MHz clock, normal speed, 9600 baud: UBRR0 = 103.
  UBRR0H = 0;
  UBRR0L = 103;
  UCSR0A = 0;
  UCSR0B = _BV(TXEN0);
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00); // 8 data bits, no parity, 1 stop bit
}

void uart0Write(char value) {
  while (!(UCSR0A & _BV(UDRE0))) { }
  UDR0 = value;
}

void uart0Print(const char *text) {
  while (*text) uart0Write(*text++);
}

void uart0PrintUnsigned(uint16_t value) {
  char buffer[6];
  snprintf(buffer, sizeof(buffer), "%u", value);
  uart0Print(buffer);
}

void uart0Print2(uint8_t value) {
  if (value < 10) uart0Write('0');
  char buffer[4];
  snprintf(buffer, sizeof(buffer), "%u", value);
  uart0Print(buffer);
}

// ------------------------- DS1307 via AVR TWI --------------------------
void twiBegin() {
  TWSR = 0; // prescaler = 1
  TWBR = 72; // 100 kHz at 16 MHz
  TWCR = _BV(TWEN);
}

bool twiWait() {
  uint32_t guard = 0;
  while (!(TWCR & _BV(TWINT))) {
    if (++guard > 100000UL) return false;
  }
  return true;
}

bool twiStart(uint8_t addressAndDirection) {
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
  if (!twiWait()) return false;
  TWDR = addressAndDirection;
  TWCR = _BV(TWINT) | _BV(TWEN);
  return twiWait();
}

bool twiWrite(uint8_t value) {
  TWDR = value;
  TWCR = _BV(TWINT) | _BV(TWEN);
  return twiWait();
}

uint8_t twiRead(bool acknowledge) {
  TWCR = _BV(TWINT) | _BV(TWEN) | (acknowledge ? _BV(TWEA) : 0);
  if (!twiWait()) return 0xFF;
  return TWDR;
}

void twiStop() {
  TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
}

uint8_t fromBcd(uint8_t value) {
  return (uint8_t)((value >> 4) * 10 + (value & 0x0F));
}

uint8_t rtcSecond = 0;
uint8_t rtcMinute = 0;
uint8_t rtcHour = 0;
uint8_t rtcDay = 0;
uint8_t rtcMonth = 0;
uint8_t rtcYear = 0;

bool readClock() {
  uint8_t raw[7];
  if (!twiStart(0xD0)) { twiStop(); return false; }
  if (!twiWrite(0x00)) { twiStop(); return false; }
  if (!twiStart(0xD1)) { twiStop(); return false; }
  for (uint8_t i = 0; i < 7; ++i) raw[i] = twiRead(i < 6);
  twiStop();

  if (raw[0] & 0x80) return false; // DS1307 clock-halt bit
  rtcSecond = fromBcd(raw[0] & 0x7F);
  rtcMinute = fromBcd(raw[1] & 0x7F);
  if (raw[2] & 0x40) { // 12-hour format
    uint8_t hour12 = fromBcd(raw[2] & 0x1F);
    bool pm = raw[2] & 0x20;
    rtcHour = (uint8_t)((hour12 % 12) + (pm ? 12 : 0));
  } else {
    rtcHour = fromBcd(raw[2] & 0x3F);
  }
  rtcDay = fromBcd(raw[4] & 0x3F);
  rtcMonth = fromBcd(raw[5] & 0x1F);
  rtcYear = fromBcd(raw[6]);

  return rtcSecond < 60 && rtcMinute < 60 && rtcHour < 24 &&
         rtcDay >= 1 && rtcDay <= 31 && rtcMonth >= 1 && rtcMonth <= 12;
}

void printTimestamp() {
  if (!readClock()) {
    uart0Print("[RTC unavailable] ");
    return;
  }
  uart0Print("20"); uart0Print2(rtcYear); uart0Write('-');
  uart0Print2(rtcMonth); uart0Write('-'); uart0Print2(rtcDay);
  uart0Write(' '); uart0Print2(rtcHour); uart0Write(':');
  uart0Print2(rtcMinute); uart0Write(':'); uart0Print2(rtcSecond);
  uart0Write(' ');
}

void logEvent(const char *message) {
  printTimestamp();
  uart0Print(message);
  uart0Print("\r\n");
}

// ------------------------- LCD1602, 4-bit mode ------------------------
void lcdSetNibble(uint8_t nibble) {
  PORTC &= (uint8_t)~LCD_DATA_MASK;
  // Match nibble bit 0..3 to LCD D4..D7 and the declared PC5..PC2 wiring.
  if (nibble & 0x01) PORTC |= _BV(LCD_D4);
  if (nibble & 0x02) PORTC |= _BV(LCD_D5);
  if (nibble & 0x04) PORTC |= _BV(LCD_D6);
  if (nibble & 0x08) PORTC |= _BV(LCD_D7);
}

void lcdPulseEnable() {
  PORTC |= _BV(LCD_E);
  _delay_us(1);
  PORTC &= (uint8_t)~_BV(LCD_E);
  _delay_us(50);
}

void lcdSend(uint8_t value, bool data) {
  if (data) PORTC |= _BV(LCD_RS);
  else PORTC &= (uint8_t)~_BV(LCD_RS);
  lcdSetNibble(value >> 4);
  lcdPulseEnable();
  lcdSetNibble(value);
  lcdPulseEnable();
  if (!data && (value == 0x01 || value == 0x02)) _delay_ms(2);
}

void lcdCommand(uint8_t command) { lcdSend(command, false); }
void lcdData(uint8_t data) { lcdSend(data, true); }

void lcdBegin() {
  DDRC |= LCD_MASK;
  PORTC &= (uint8_t)~LCD_MASK;
  _delay_ms(20);
  PORTC &= (uint8_t)~_BV(LCD_RS);
  lcdSetNibble(0x03); lcdPulseEnable(); _delay_ms(5);
  lcdSetNibble(0x03); lcdPulseEnable(); _delay_us(150);
  lcdSetNibble(0x03); lcdPulseEnable(); _delay_us(150);
  lcdSetNibble(0x02); lcdPulseEnable();
  lcdCommand(0x28); // 4-bit, two lines, 5x8 font
  lcdCommand(0x0C); // display on, cursor off
  lcdCommand(0x06); // increment cursor
  lcdCommand(0x01); // clear display
}

void lcdWriteLine(uint8_t row, const char *text) {
  lcdCommand(row == 0 ? 0x80 : 0xC0);
  for (uint8_t i = 0; i < 16; ++i) {
    char value = text[i];
    lcdData(value ? value : ' ');
  }
}

void updateDisplay() {
  char first[17] = "                ";
  char second[17] = "                ";
  switch (systemState) {
    case STATE_OFF:
      snprintf(first, sizeof(first), "System OFF");
      snprintf(second, sizeof(second), "Press ON button");
      break;
    case STATE_IDLE:
      snprintf(first, sizeof(first), "IDLE: Armed");
      snprintf(second, sizeof(second), "LDR:%4u Tilt:%c", ldrReading,
               tiltDetected ? 'Y' : 'N');
      break;
    case STATE_ACTIVE:
      snprintf(first, sizeof(first), "ACTIVE: Alarm");
      snprintf(second, sizeof(second), "LDR:%4u Tilt:%c", ldrReading,
               tiltDetected ? 'Y' : 'N');
      break;
    case STATE_ERROR:
      snprintf(first, sizeof(first), "ERROR: Sensor");
      snprintf(second, sizeof(second), "Fault - RESET");
      break;
  }
  lcdWriteLine(0, first);
  lcdWriteLine(1, second);
}

// ------------------------- ADC and input pins --------------------------
void adcBegin() {
  ADMUX = _BV(REFS0); // AVcc reference, ADC0 selected
  ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0); // /128
  DIDR0 |= _BV(ADC0D);
}

uint16_t readAdc0() {
  ADMUX = (uint8_t)((ADMUX & 0xF0) | 0); // keep reference, select ADC0
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) { }
  return ADC;
}

bool readTiltDetected() {
  return (PINE & _BV(TILT_BIT)) == 0; // switch closes to GND when tilted
}

bool rawResetHigh() { return (PINE & _BV(RESET_BIT)) != 0; }
bool rawStartHigh() { return (PINE & _BV(START_BIT)) != 0; }
bool rawOffHigh() { return (PING & _BV(OFF_BIT)) != 0; }

bool buttonPressedEvent(ButtonDebouncer &button, bool rawHigh, uint32_t now) {
  if (rawHigh != button.rawHigh) {
    button.rawHigh = rawHigh;
    button.changedAt = now;
  }
  if ((uint32_t)(now - button.changedAt) >= BUTTON_DEBOUNCE_MS &&
      button.stableHigh != button.rawHigh) {
    button.stableHigh = button.rawHigh;
    return !button.stableHigh;
  }
  return false;
}

void sampleSensors(uint32_t now) {
  ldrReading = readAdc0();
  tiltDetected = readTiltDetected();
  // A sustained zero reading is treated as a disconnected/faulty LDR.
  // Keep the existing high-rail fault check as well, with the same 2 s hold.
  if (ldrReading == 0 || ldrReading >= LDR_FAULT_HIGH) {
    if (!sensorFaultTiming) {
      sensorFaultTiming = true;
      sensorFaultStartedAt = now;
    }
    ldrFault = (uint32_t)(now - sensorFaultStartedAt) >=
               SENSOR_FAULT_CONFIRMATION_MS;
  } else {
    sensorFaultTiming = false;
    ldrFault = false;
  }
}

// ------------------------- LEDs and passive buzzer ---------------------
void setOnlyStateLed(SystemState state) {
  PORTA &= (uint8_t)~LED_MASK;
  if (state == STATE_OFF) PORTA |= _BV(OFF_LED_BIT);
  else if (state == STATE_IDLE) PORTA |= _BV(IDLE_LED_BIT);
  else if (state == STATE_ACTIVE) PORTA |= _BV(ACTIVE_LED_BIT);
  else PORTA |= _BV(ERROR_LED_BIT);
}

void buzzerBegin() {
  DDRH |= _BV(BUZZER_BIT);
  TCCR4A = 0;
  TCCR4B = 0;
  TCNT4 = 0;
  OCR4A = 999; // 1 kHz with /8 prescaler, output toggled at each compare
  OCR4C = 999;
  TCCR4B = _BV(WGM42) | _BV(CS41); // CTC mode, prescaler /8
  PORTH &= (uint8_t)~_BV(BUZZER_BIT);
}

void buzzerTone(uint16_t frequencyHz) {
  if (frequencyHz < 100) frequencyHz = 100;
  uint16_t top = (uint16_t)(F_CPU / (16UL * frequencyHz) - 1UL);
  OCR4A = top;
  OCR4C = top;
  TCCR4A = (TCCR4A & (uint8_t)~(_BV(COM4C1) | _BV(COM4C0))) | _BV(COM4C0);
}

void buzzerOff() {
  TCCR4A &= (uint8_t)~(_BV(COM4C1) | _BV(COM4C0));
  PORTH &= (uint8_t)~_BV(BUZZER_BIT);
}

void updateActuator(uint32_t now) {
  if (systemState == STATE_ACTIVE) {
    bool shouldSound = (uint32_t)(now - activeStartedAt) < ALARM_DURATION_MS;
    if (shouldSound && !alarmSounding) {
      sirenHighTone = false;
      lastSirenChangeAt = now;
      buzzerTone(700);
      alarmSounding = true;
      logEvent("Alarm ON");
    } else if (shouldSound &&
               (uint32_t)(now - lastSirenChangeAt) >=
                   ACTIVE_SIREN_INTERVAL_MS) {
      // UK-style two-tone police siren: alternate a lower and higher tone.
      lastSirenChangeAt = now;
      sirenHighTone = !sirenHighTone;
      buzzerTone(sirenHighTone ? 1100 : 700);
    } else if (!shouldSound && alarmSounding) {
      buzzerOff();
      alarmSounding = false;
      logEvent("Alarm OFF (2-minute limit)");
    }
  } else if (systemState == STATE_ERROR) {
    if ((uint32_t)(now - lastSirenChangeAt) >= 300UL) {
      lastSirenChangeAt = now;
      sirenHighTone = !sirenHighTone;
      buzzerTone(sirenHighTone ? 1900 : 900);
      alarmSounding = true;
    }
  } else if (alarmSounding) {
    buzzerOff();
    alarmSounding = false;
  }
}

// ------------------------- State machine -------------------------------
const char *stateName(SystemState state) {
  switch (state) {
    case STATE_OFF: return "OFF";
    case STATE_IDLE: return "IDLE";
    case STATE_ACTIVE: return "ACTIVE";
    case STATE_ERROR: return "ERROR";
  }
  return "UNKNOWN";
}

void enterState(SystemState nextState) {
  SystemState previous = systemState;
  systemState = nextState;
  setOnlyStateLed(nextState);
  uint32_t now = millis();
  lastReportAt = now;
  lastBlinkAt = now;
  lastSampleAt = now;
  activeLedOn = true;
  if (nextState == STATE_ACTIVE) {
    activeStartedAt = now;
    alarmSounding = false;
    lightTiming = false;
  } else if (nextState == STATE_ERROR) {
    lastSirenChangeAt = now - 300UL;
    sirenHighTone = false;
    alarmSounding = false;
  } else {
    buzzerOff();
    alarmSounding = false;
    lightTiming = false;
  }
  firstSensorDisplayPending =
      (nextState == STATE_IDLE || nextState == STATE_ACTIVE);
  updateDisplay();
  if (previous != nextState) {
    char message[40];
    snprintf(message, sizeof(message), "State %s -> %s", stateName(previous),
             stateName(nextState));
    logEvent(message);
  }

  // The ON interrupt is enabled only while the state machine is OFF.
  if (nextState == STATE_OFF) {
    startInterruptPending = false;
    attachInterrupt(digitalPinToInterrupt(2), startButtonISR, FALLING);
  } else {
    detachInterrupt(digitalPinToInterrupt(2));
    startInterruptPending = false;
  }
}

void setupRegisters() {
  // State LEDs are active-high outputs on PORTA.
  DDRA |= LED_MASK;
  PORTA &= (uint8_t)~LED_MASK;

  // Inputs use internal pull-ups; buttons and tilt switch connect to GND.
  DDRE &= (uint8_t)~(_BV(TILT_BIT) | _BV(START_BIT) | _BV(RESET_BIT));
  PORTE |= _BV(TILT_BIT) | _BV(START_BIT) | _BV(RESET_BIT);
  DDRG &= (uint8_t)~_BV(OFF_BIT);
  PORTG |= _BV(OFF_BIT);
}

void setup() {
  cli();
  setupRegisters();
  adcBegin();
  uart0Begin();
  twiBegin();
  buzzerBegin();
  lcdBegin();
  sei();

  uint32_t now = millis();
  startButton = {rawStartHigh(), rawStartHigh(), now};
  resetButton = {rawResetHigh(), rawResetHigh(), now};
  offButton = {rawOffHigh(), rawOffHigh(), now};

  uart0Print("Smart Motorcycle Anti-Theft System ready\r\n");
  enterState(STATE_OFF);
}

void loop() {
  uint32_t now = millis();
  buttonPressedEvent(startButton, rawStartHigh(), now);
  bool resetPressed = buttonPressedEvent(resetButton, rawResetHigh(), now);
  bool offPressed = buttonPressedEvent(offButton, rawOffHigh(), now);

  if (offPressed && systemState != STATE_OFF) {
    enterState(STATE_OFF);
  } else if (systemState == STATE_OFF) {
    // Clear the latched interrupt only after the debounced release is stable.
    if (startButton.rawHigh && startButton.stableHigh) {
      startInterruptPending = false;
    }
    // Act on the debounced held-low state, not a one-loop press pulse. This
    // avoids missing a press if the interrupt arrives between loop samples.
    if (!startButton.stableHigh && startInterruptPending) {
      startInterruptPending = false;
      enterState(STATE_IDLE);
    }
  } else if (systemState == STATE_ERROR) {
    if (resetPressed) {
      sensorFaultTiming = false;
      ldrFault = false;
      enterState(STATE_IDLE);
    }
  } else if ((systemState == STATE_IDLE || systemState == STATE_ACTIVE) &&
             resetPressed && systemState == STATE_ACTIVE) {
    enterState(STATE_IDLE);
  }

  if (systemState == STATE_IDLE || systemState == STATE_ACTIVE) {
    if ((uint32_t)(now - lastSampleAt) >= SAMPLE_INTERVAL_MS) {
      lastSampleAt = now;
      sampleSensors(now);
      if (firstSensorDisplayPending) {
        updateDisplay();
        firstSensorDisplayPending = false;
      }
      if (ldrFault) {
        enterState(STATE_ERROR);
      } else if (systemState == STATE_IDLE) {
        if (tiltDetected) {
          enterState(STATE_ACTIVE);
        } else if (ldrReading > LDR_LIGHT_THRESHOLD) {
          if (!lightTiming) {
            lightTiming = true;
            lightDetectedStartedAt = now;
          } else if ((uint32_t)(now - lightDetectedStartedAt) >=
                     LIGHT_CONFIRMATION_MS) {
            enterState(STATE_ACTIVE);
          }
        } else {
          lightTiming = false;
        }
      } else if (systemState == STATE_ACTIVE) {
        bool sensorStillTriggered = tiltDetected ||
                                    ldrReading > LDR_CLEAR_THRESHOLD;
        bool alarmTimeExpired =
            (uint32_t)(now - activeStartedAt) >= ALARM_DURATION_MS;
        if (alarmTimeExpired && !sensorStillTriggered) {
          enterState(STATE_IDLE);
        }
      }
    }
  }

  // Flash the ACTIVE LED without blocking the state machine.
  if (systemState == STATE_ACTIVE &&
      (uint32_t)(now - lastBlinkAt) >= 400UL) {
    lastBlinkAt = now;
    activeLedOn = !activeLedOn;
    if (activeLedOn) PORTA |= _BV(ACTIVE_LED_BIT);
    else PORTA &= (uint8_t)~_BV(ACTIVE_LED_BIT);
  }

  updateActuator(now);

  // Refresh the LCD and log sensor values once per minute in monitored states.
  if ((systemState == STATE_IDLE || systemState == STATE_ACTIVE) &&
      (uint32_t)(now - lastReportAt) >= REPORT_INTERVAL_MS) {
    lastReportAt = now;
    updateDisplay();
    printTimestamp();
    uart0Print("Sensors: LDR="); uart0PrintUnsigned(ldrReading);
    uart0Print(" tilt="); uart0Print(tiltDetected ? "TRIGGERED" : "clear");
    uart0Print("\r\n");
  }
}
