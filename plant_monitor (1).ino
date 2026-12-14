//Tiago Shettini, Nicholas, Nicholas P Sankovich

#include <LiquidCrystal.h>

//Types

enum SystemState { STATE_OFF, STATE_IDLE, STATE_WARNING, STATE_ACTIVE, STATE_ERROR };
const char* const STATE_NAMES[] = { "OFF", "IDLE", "WARNING", "ACTIVE", "ERROR" };

struct SensorReading {
  int average;
  int spread;
  bool fault;
  const char* faultReason;
};

struct DebouncedButton {
  uint8_t stable;            
  uint8_t lastRaw;
  unsigned long lastChange;
};

//Pins / register bits 

const int ON_BUTTON_PIN = 2;              
const uint8_t ON_BUTTON_BIT    = PE4;     
const uint8_t OFF_BUTTON_BIT   = PE5;     
const uint8_t RESET_BUTTON_BIT = PG5;     
const uint8_t BUZZER_BIT       = PH5;     
const uint8_t SENSOR_CHANNEL   = 0;       


const uint8_t STATE_LED_BITS[] = { PC7, PC6, PC5, PC4, PC3 };
const uint8_t LED_MASK = (1 << PC7) | (1 << PC6) | (1 << PC5) | (1 << PC4) | (1 << PC3);

LiquidCrystal lcd(22, 23, 24, 25, 26, 27);

const uint8_t DS1307_ADDRESS = 0x68;   

//  Settings 

// Moisture Sensor higher reading = drier.

const int DRY_VALUE = 660;     
const int WET_VALUE = 270;     

const int WATER_SOON_PERCENT = 30;
const int WATER_NOW_PERCENT  = 10;
const int HYSTERESIS         = 2;

const int SENSOR_MIN_VALID = 10;
const int SENSOR_MAX_VALID = 1015;
const int NOISE_LIMIT      = 150;
const unsigned long STUCK_TIMEOUT_MS = 600000UL;   
const int SAMPLES_PER_READING = 10;

const unsigned long READ_INTERVAL_MS    = 1000;    
const unsigned long DISPLAY_INTERVAL_MS = 60000;   
const unsigned long BEEP_ON_MS          = 200;
const unsigned long BEEP_OFF_MS         = 800;
const unsigned long BEEP_FREQ_HZ        = 2000;
const unsigned long DEBOUNCE_MS         = 30;
const unsigned long ON_ISR_DEBOUNCE_MS  = 200;

const uint16_t BUZZER_TOP = (F_CPU / (2UL * 8UL * BEEP_FREQ_HZ)) - 1;

//Global variables 

volatile SystemState currentState = STATE_OFF;   

int moisturePercent = -1;          
unsigned long lastRead = 0;
unsigned long lastDisplay = 0;

int lastSampleValue = -1;
unsigned long lastVariationTime = 0;

bool actuatorActive = false;
bool buzzerSounding = false;
unsigned long lastBeepChange = 0;

bool rtcOk = false;

volatile bool onButtonFlag = false;
volatile unsigned long lastOnPressTime = 0;

DebouncedButton offButton   = { 1, 1, 0 };
DebouncedButton resetButton = { 1, 1, 0 };



void gpioInit() {
  // State LEDs 
  DDRC  |= LED_MASK;
  PORTC &= ~LED_MASK;

  // Buzzer on output, LOW
  DDRH  |= (1 << BUZZER_BIT);
  PORTH &= ~(1 << BUZZER_BIT);

  // ON  and OFF 
  DDRE  &= ~((1 << ON_BUTTON_BIT) | (1 << OFF_BUTTON_BIT));
  PORTE |=  ((1 << ON_BUTTON_BIT) | (1 << OFF_BUTTON_BIT));

  // RESET button 
  DDRG  &= ~(1 << RESET_BUTTON_BIT);
  PORTG |=  (1 << RESET_BUTTON_BIT);

  // Sensor pin A0 
  DDRF  &= ~(1 << PF0);
  PORTF &= ~(1 << PF0);
}

uint8_t readOffButton()   { return (PINE & (1 << OFF_BUTTON_BIT))   ? 1 : 0; }
uint8_t readResetButton() { return (PING & (1 << RESET_BUTTON_BIT)) ? 1 : 0; }



void U0init(unsigned long baud) {
  UCSR0A = 0x00;                                  
  UCSR0B = (1 << TXEN0) | (1 << RXEN0);           
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);         
  UBRR0  = (F_CPU / 16 / baud) - 1;               
}

void U0putchar(char c) {
  while (!(UCSR0A & (1 << UDRE0))) { }            
  UDR0 = c;
}

void U0print(const char* s) {
  while (*s) U0putchar(*s++);
}

void U0println(const char* s) {
  U0print(s);
  U0putchar('\r');
  U0putchar('\n');
}



void adcInit() {
  ADMUX  = (1 << REFS0);                          
  ADCSRB = 0x00;                               
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);  
}

uint16_t adcRead(uint8_t channel) {
  ADMUX = (ADMUX & 0xE0) | (channel & 0x07);      
  if (channel > 7) ADCSRB |=  (1 << MUX5);
  else             ADCSRB &= ~(1 << MUX5);
  ADCSRA |= (1 << ADSC);                          // start conversion
  while (ADCSRA & (1 << ADSC)) { }                
  return ADC;                                     
}



// TWI status codes 
const uint8_t TW_START_SENT   = 0x08;
const uint8_t TW_RESTART_SENT = 0x10;
const uint8_t TW_SLA_W_ACK    = 0x18;
const uint8_t TW_DATA_W_ACK   = 0x28;
const uint8_t TW_SLA_R_ACK    = 0x40;

void twiInit() {
  PORTD |= (1 << PD0) | (1 << PD1);               
  TWSR = 0x00;                                    
  TWBR = ((F_CPU / 100000UL) - 16) / 2;           
  TWCR = (1 << TWEN);                             
}


bool twiWait() {
  for (uint16_t n = 0; n < 30000; n++) {
    if (TWCR & (1 << TWINT)) return true;
  }
  return false;
}

bool twiStart() {
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
  if (!twiWait()) return false;
  uint8_t status = TWSR & 0xF8;
  return status == TW_START_SENT || status == TW_RESTART_SENT;
}

void twiStop() {
  TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
  for (uint16_t n = 0; n < 30000 && (TWCR & (1 << TWSTO)); n++) { }
}

bool twiWrite(uint8_t data, uint8_t expectedStatus) {
  TWDR = data;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!twiWait()) return false;
  return (TWSR & 0xF8) == expectedStatus;
}

bool twiRead(uint8_t &data, bool sendAck) {
  TWCR = (1 << TWINT) | (1 << TWEN) | (sendAck ? (1 << TWEA) : 0);
  if (!twiWait()) return false;
  data = TWDR;
  return true;
}



uint8_t bcdToDec(uint8_t b) { return (b >> 4) * 10 + (b & 0x0F); }
uint8_t decToBcd(uint8_t d) { return ((d / 10) << 4) | (d % 10); }

bool rtcReadRegisters(uint8_t firstReg, uint8_t* buf, uint8_t count) {
  bool ok = twiStart()
         && twiWrite(DS1307_ADDRESS << 1, TW_SLA_W_ACK)         
         && twiWrite(firstReg, TW_DATA_W_ACK)                    
         && twiStart()                                           
         && twiWrite((DS1307_ADDRESS << 1) | 1, TW_SLA_R_ACK);   
  for (uint8_t i = 0; ok && i < count; i++) {
    ok = twiRead(buf[i], i < count - 1);                         
  }
  twiStop();
  return ok;
}

bool rtcWriteRegisters(uint8_t firstReg, const uint8_t* buf, uint8_t count) {
  bool ok = twiStart()
         && twiWrite(DS1307_ADDRESS << 1, TW_SLA_W_ACK)
         && twiWrite(firstReg, TW_DATA_W_ACK);
  for (uint8_t i = 0; ok && i < count; i++) {
    ok = twiWrite(buf[i], TW_DATA_W_ACK);
  }
  twiStop();
  return ok;
}

// Reads hours, minutes, seconds
bool rtcGetTime(uint8_t &h, uint8_t &m, uint8_t &s) {
  uint8_t r[3];
  if (!rtcReadRegisters(0x00, r, 3)) return false;
  s = bcdToDec(r[0] & 0x7F);                      
  m = bcdToDec(r[1] & 0x7F);
  if (r[2] & 0x40) {                              
    h = bcdToDec(r[2] & 0x1F) % 12;
    if (r[2] & 0x20) h += 12;                     
  } else {                                        
    h = bcdToDec(r[2] & 0x3F);
  }
  return true;
}

void setupRtc() {
  twiInit();
  uint8_t secondsReg;
  rtcOk = rtcReadRegisters(0x00, &secondsReg, 1);
  if (!rtcOk) {
    U0println("WARNING: RTC not found - check SDA (20) / SCL (21) wiring");
    return;
  }
  
  if (secondsReg & 0x80) {
    const char* t = __TIME__;                     
    uint8_t timeRegs[3];
    timeRegs[0] = decToBcd((t[6] - '0') * 10 + (t[7] - '0'));   
    timeRegs[1] = decToBcd((t[3] - '0') * 10 + (t[4] - '0'));   
    timeRegs[2] = decToBcd((t[0] - '0') * 10 + (t[1] - '0'));   
    rtcWriteRegisters(0x00, timeRegs, 3);
  }
}

void printTimestamp() {
  char buf[12];
  uint8_t h, m, s;
  if (rtcOk && rtcGetTime(h, m, s)) {
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", h, m, s);
  } else {
    strcpy(buf, "--:--:--");
  }
  U0print(buf);
  U0print(" - ");
}

void logEvent(const char* message) {
  printTimestamp();
  U0println(message);
}


SensorReading readSensor(unsigned long now) {
  SensorReading r;
  long total = 0;
  int lowest = 1023;
  int highest = 0;

  for (int i = 0; i < SAMPLES_PER_READING; i++) {   
    int v = adcRead(SENSOR_CHANNEL);
    total += v;
    if (v < lowest)  lowest = v;
    if (v > highest) highest = v;
    if (v != lastSampleValue) {
      lastSampleValue = v;
      lastVariationTime = now;
    }
  }

  r.average = total / SAMPLES_PER_READING;
  r.spread = highest - lowest;
  r.fault = false;
  r.faultReason = "";

  if (r.average < SENSOR_MIN_VALID || r.average > SENSOR_MAX_VALID) {
    r.fault = true;
    r.faultReason = "Sensor out of range / disconnected";
  } else if (r.spread > NOISE_LIMIT) {
    r.fault = true;
    r.faultReason = "Invalid sensor data (unstable)";
  } else if (now - lastVariationTime > STUCK_TIMEOUT_MS) {
    r.fault = true;
    r.faultReason = "No sensor variation";
  }
  return r;
}

int moistureFromRaw(int raw) {
  long percent = (long)(DRY_VALUE - raw) * 100L / (DRY_VALUE - WET_VALUE);
  if (percent < 0)   percent = 0;
  if (percent > 100) percent = 100;
  return (int)percent;
}



void buzzerToneOn() {
  TCCR4B = 0;                                     
  TCNT4  = 0;
  OCR4A  = BUZZER_TOP;                            
  OCR4C  = 0;
  TCCR4A = (1 << COM4C0);                         
  TCCR4B = (1 << WGM42) | (1 << CS41);            
}

void buzzerToneOff() {
  TCCR4B = 0;                                     
  TCCR4A = 0;                                     
  PORTH &= ~(1 << BUZZER_BIT);                    

void actuatorOn() {
  if (!actuatorActive) {
    actuatorActive = true;
    buzzerSounding = false;
    // first beep right away
    lastBeepChange = millis() - BEEP_OFF_MS;      
    logEvent("Buzzer alarm ON");
  }
}

void actuatorOff() {
  buzzerToneOff();
  buzzerSounding = false;
  if (actuatorActive) {
    actuatorActive = false;
    logEvent("Buzzer alarm OFF");
  }
}

void updateActuator(unsigned long now) {
  if (!actuatorActive) return;
  unsigned long wait = buzzerSounding ? BEEP_ON_MS : BEEP_OFF_MS;
  if (now - lastBeepChange >= wait) {
    buzzerSounding = !buzzerSounding;
    if (buzzerSounding) buzzerToneOn();
    else                buzzerToneOff();
    lastBeepChange = now;
  }
}



void setStateLed(SystemState s) {
  PORTC &= ~LED_MASK;                            
  PORTC |= (1 << STATE_LED_BITS[s]);            
}



void showMoisture() {
  lcd.setCursor(0, 1);
  lcd.print("Moisture: ");
  if (moisturePercent < 0) lcd.print("--");
  else                     lcd.print(moisturePercent);
  lcd.print("%  ");
}

void showStateOnLcd() {
  lcd.clear();
  switch (currentState) {
    case STATE_OFF:
      lcd.print("System OFF");
      lcd.setCursor(0, 1);
      lcd.print("Press ON button");
      break;
    case STATE_IDLE:
      lcd.print("IDLE: Plant OK");
      showMoisture();
      break;
    case STATE_WARNING:
      lcd.print("WARN: Water soon");
      showMoisture();
      break;
    case STATE_ACTIVE:
      lcd.print("ACTIVE:WATER NOW");
      showMoisture();
      break;
    case STATE_ERROR:
      lcd.print("ERROR:");
      lcd.setCursor(0, 1);
      lcd.print("Sensor Fault");
      break;
  }
}


bool isMonitoringState(SystemState s) {
  return s == STATE_IDLE || s == STATE_WARNING || s == STATE_ACTIVE;
}

void enterState(SystemState s) {
  if (s != STATE_ACTIVE) actuatorOff();           

  currentState = s;
  setStateLed(s);

  char msg[48];
  if (isMonitoringState(s) && moisturePercent >= 0) {
    snprintf(msg, sizeof(msg), "%s state entered (moisture=%d%%)", STATE_NAMES[s], moisturePercent);
  } else {
    snprintf(msg, sizeof(msg), "%s state entered", STATE_NAMES[s]);
  }
  logEvent(msg);

  showStateOnLcd();

  if (s == STATE_ACTIVE) actuatorOn();
}

void changeState(SystemState s) {
  if (s != currentState) enterState(s);
}

void enterErrorState(const char* reason, int raw) {
  actuatorOff();                                 
  enterState(STATE_ERROR);
  char msg[64];
  snprintf(msg, sizeof(msg), "ERROR: %s (raw=%d)", reason, raw);
  logEvent(msg);
}

SystemState nextStateFromMoisture(SystemState s, int percent) {
  switch (s) {
    case STATE_IDLE:
      if (percent < WATER_NOW_PERCENT)   return STATE_ACTIVE;
      if (percent <= WATER_SOON_PERCENT) return STATE_WARNING;
      return STATE_IDLE;
    case STATE_WARNING:
      if (percent < WATER_NOW_PERCENT)               return STATE_ACTIVE;
      if (percent > WATER_SOON_PERCENT + HYSTERESIS) return STATE_IDLE;
      return STATE_WARNING;
    case STATE_ACTIVE:
      if (percent > WATER_SOON_PERCENT + HYSTERESIS) return STATE_IDLE;
      if (percent >= WATER_NOW_PERCENT + HYSTERESIS) return STATE_WARNING;
      return STATE_ACTIVE;
    default:
      return s;                                 
  }
}

void clearVariables(unsigned long now) {
  moisturePercent = -1;
  lastSampleValue = -1;
  lastVariationTime = now;
  lastRead = now - READ_INTERVAL_MS;              
  lastDisplay = now - DISPLAY_INTERVAL_MS;        
}

void runSensorCheck(unsigned long now) {
  SensorReading r = readSensor(now);

  if (r.fault) {
    enterErrorState(r.faultReason, r.average);
    return;
  }

  moisturePercent = moistureFromRaw(r.average);
  changeState(nextStateFromMoisture(currentState, moisturePercent));

  if (now - lastDisplay >= DISPLAY_INTERVAL_MS) {
    lastDisplay = now;
    showMoisture();
    char msg[48];
    snprintf(msg, sizeof(msg), "%s reading: raw=%d moisture=%d%%",
             STATE_NAMES[currentState], r.average, moisturePercent);
    logEvent(msg);
  }
}



void onButtonISR() {
  unsigned long t = millis();
  if (currentState == STATE_OFF && t - lastOnPressTime > ON_ISR_DEBOUNCE_MS) {
    onButtonFlag = true;
    lastOnPressTime = t;
  }
}

bool wasPressed(DebouncedButton &b, uint8_t raw, unsigned long now) {
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastChange = now;
  }
  if (now - b.lastChange >= DEBOUNCE_MS && raw != b.stable) {
    b.stable = raw;
    if (raw == 0) return true;                    // LOW = pressed
  }
  return false;
}

void handleButtons(unsigned long now) {
  bool offPressed   = wasPressed(offButton,   readOffButton(),   now);
  bool resetPressed = wasPressed(resetButton, readResetButton(), now);

  bool onPressed = false;
  noInterrupts();
  if (onButtonFlag) {
    onPressed = true;
    onButtonFlag = false;
  }
  interrupts();

  if (currentState == STATE_OFF) {                
    if (onPressed) {
      logEvent("ON button pressed");
      clearVariables(now);
      enterState(STATE_IDLE);
    }
    return;
  }
// OFF has priority over RESET
  if (offPressed) {                               
    logEvent("OFF button pressed");
    enterState(STATE_OFF);
    return;
  }

  if (resetPressed) {
    logEvent("RESET button pressed");
    actuatorOff();
    clearVariables(now);
    enterState(STATE_IDLE);
  }
}

//Main

void setup() {
  U0init(9600);
  gpioInit();
  adcInit();
  attachInterrupt(digitalPinToInterrupt(ON_BUTTON_PIN), onButtonISR, FALLING);

  lcd.begin(16, 2);
  setupRtc();

  logEvent("System powered up");
  enterState(STATE_OFF);
}

void loop() {
  unsigned long now = millis();

  handleButtons(now);

  if (isMonitoringState(currentState) && now - lastRead >= READ_INTERVAL_MS) {
    lastRead = now;
    runSensorCheck(now);
  }

  updateActuator(millis());
}
