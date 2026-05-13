/*
  Arduino Nano / ATmega328P

  Funktionen:
  - 4 Eingänge, Abtastung alle 1 ms per Timer1-Interrupt
  - individueller Filter pro Eingang:
      Mindest-High-Zeit, Mindest-Low-Zeit
  - bei gültiger steigender Flanke:
      16-Bit Zähler++
      zugehöriger Ausgang erhält einen Puls
  - 4 Ausgänge mit individueller High- und Low-Zeit
  - Parameter liegen im EEPROM
  - Parameter per serieller Schnittstelle änderbar und speicherbar

  Serielles Protokoll:
    help
    show
    showeeprom
    defaults
    load
    save
    set in <ch> <minHighMs> <minLowMs>
    set out <ch> <highMs> <lowMs>
    count
    resetcount
    status
*/

#include <Arduino.h>
#include <avr/interrupt.h>
#include <EEPROM.h>

// ------------------------------------------------------------
// GPIO-Konfiguration
// ------------------------------------------------------------
#define NUM_CHANNELS 4

// Eingänge: PC0..PC3 = A0..A3
#define CH0_IN_PIN  A0   // PC0
#define CH1_IN_PIN  A1   // PC1
#define CH2_IN_PIN  A2   // PC2
#define CH3_IN_PIN  A3   // PC3

// Ausgänge: PD4..PD7 = D4..D7
#define CH0_OUT_PIN 4    // PD4
#define CH1_OUT_PIN 5    // PD5
#define CH2_OUT_PIN 6    // PD6
#define CH3_OUT_PIN 7    // PD7

#define CH0_USE_PULLUP false
#define CH1_USE_PULLUP false
#define CH2_USE_PULLUP false
#define CH3_USE_PULLUP false

// Bei Pullup und aktivem LOW-Signal auf true
#define CH0_INVERT_IN  false
#define CH1_INVERT_IN  false
#define CH2_INVERT_IN  false
#define CH3_INVERT_IN  false

// Ausgänge bei Bedarf invertieren
#define CH0_INVERT_OUT false
#define CH1_INVERT_OUT false
#define CH2_INVERT_OUT false
#define CH3_INVERT_OUT false

// ------------------------------------------------------------
// Default-Parameter
// ------------------------------------------------------------
#define DEF_CH0_MIN_HIGH_MS 15
#define DEF_CH0_MIN_LOW_MS  15
#define DEF_CH0_OUT_HIGH_MS 1000
#define DEF_CH0_OUT_LOW_MS  1000

#define DEF_CH1_MIN_HIGH_MS 15
#define DEF_CH1_MIN_LOW_MS  15
#define DEF_CH1_OUT_HIGH_MS 1000
#define DEF_CH1_OUT_LOW_MS  1000

#define DEF_CH2_MIN_HIGH_MS 15
#define DEF_CH2_MIN_LOW_MS  15
#define DEF_CH2_OUT_HIGH_MS 1000
#define DEF_CH2_OUT_LOW_MS  1000

#define DEF_CH3_MIN_HIGH_MS 15
#define DEF_CH3_MIN_LOW_MS  15
#define DEF_CH3_OUT_HIGH_MS 1000
#define DEF_CH3_OUT_LOW_MS  1000

// ------------------------------------------------------------
// EEPROM-Datenstruktur
// ------------------------------------------------------------
#define EEPROM_MAGIC   0x4B504C53UL  // "KPLS"
#define EEPROM_VERSION 1

struct ChannelParams
{
  uint16_t minHighMs;
  uint16_t minLowMs;
  uint16_t outHighMs;
  uint16_t outLowMs;
};

struct EepromData
{
  uint32_t magic;
  uint16_t version;
  ChannelParams ch[NUM_CHANNELS];
  uint16_t crc;
};

// ------------------------------------------------------------
// Laufzeitdaten
// ------------------------------------------------------------
struct InputHwConfig
{
  uint8_t pin;
  bool invert;
  bool usePullup;
};

struct OutputHwConfig
{
  uint8_t pin;
  bool invert;
};

struct InputState
{
  bool rawState;
  bool filteredState;
  uint16_t stableRawTimeMs;
  volatile uint16_t risingCount;
};

enum OutputPhase : uint8_t
{
  OUT_IDLE = 0,
  OUT_HIGH_PHASE,
  OUT_LOW_PHASE
};

struct OutputState
{
  OutputPhase phase;
  uint16_t phaseTimeMs;
  volatile uint16_t pendingPulses;
};

const InputHwConfig g_inputHw[NUM_CHANNELS] =
{
  { CH0_IN_PIN, CH0_INVERT_IN, CH0_USE_PULLUP },
  { CH1_IN_PIN, CH1_INVERT_IN, CH1_USE_PULLUP },
  { CH2_IN_PIN, CH2_INVERT_IN, CH2_USE_PULLUP },
  { CH3_IN_PIN, CH3_INVERT_IN, CH3_USE_PULLUP }
};

const OutputHwConfig g_outputHw[NUM_CHANNELS] =
{
  { CH0_OUT_PIN, CH0_INVERT_OUT },
  { CH1_OUT_PIN, CH1_INVERT_OUT },
  { CH2_OUT_PIN, CH2_INVERT_OUT },
  { CH3_OUT_PIN, CH3_INVERT_OUT }
};

// Aktive Parameter im RAM
ChannelParams g_params[NUM_CHANNELS];

// Zustände
volatile InputState  g_inputState[NUM_CHANNELS];
volatile OutputState g_outputState[NUM_CHANNELS];

// ------------------------------------------------------------
// Serielle Kommandozeile
// ------------------------------------------------------------
static char g_cmdLine[96];
static uint8_t g_cmdPos = 0;

// ------------------------------------------------------------
// CRC16-CCITT
// ------------------------------------------------------------
uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
  uint16_t crc = 0xFFFF;

  for (size_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++)
    {
      if (crc & 0x8000)
      {
        crc = (crc << 1) ^ 0x1021;
      }
      else
      {
        crc <<= 1;
      }
    }
  }
  return crc;
}

// ------------------------------------------------------------
// Default-Parameter
// ------------------------------------------------------------
void loadDefaultParams(ChannelParams *dst)
{
  dst[0].minHighMs = DEF_CH0_MIN_HIGH_MS;
  dst[0].minLowMs  = DEF_CH0_MIN_LOW_MS;
  dst[0].outHighMs = DEF_CH0_OUT_HIGH_MS;
  dst[0].outLowMs  = DEF_CH0_OUT_LOW_MS;

  dst[1].minHighMs = DEF_CH1_MIN_HIGH_MS;
  dst[1].minLowMs  = DEF_CH1_MIN_LOW_MS;
  dst[1].outHighMs = DEF_CH1_OUT_HIGH_MS;
  dst[1].outLowMs  = DEF_CH1_OUT_LOW_MS;

  dst[2].minHighMs = DEF_CH2_MIN_HIGH_MS;
  dst[2].minLowMs  = DEF_CH2_MIN_LOW_MS;
  dst[2].outHighMs = DEF_CH2_OUT_HIGH_MS;
  dst[2].outLowMs  = DEF_CH2_OUT_LOW_MS;

  dst[3].minHighMs = DEF_CH3_MIN_HIGH_MS;
  dst[3].minLowMs  = DEF_CH3_MIN_LOW_MS;
  dst[3].outHighMs = DEF_CH3_OUT_HIGH_MS;
  dst[3].outLowMs  = DEF_CH3_OUT_LOW_MS;
}

// ------------------------------------------------------------
// Parameter validieren
// ------------------------------------------------------------
bool sanitizeParams(ChannelParams *p)
{
  bool changed = false;

  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    if (p[i].minHighMs == 0) { p[i].minHighMs = 1; changed = true; }
    if (p[i].minLowMs  == 0) { p[i].minLowMs  = 1; changed = true; }
    if (p[i].outHighMs == 0) { p[i].outHighMs = 1; changed = true; }
    if (p[i].outLowMs  == 0) { p[i].outLowMs  = 1; changed = true; }
  }

  return changed;
}

// ------------------------------------------------------------
// RAM-Parameter schreiben/lesen atomar
// ------------------------------------------------------------
void setRuntimeParams(const ChannelParams *src)
{
  noInterrupts();
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    g_params[i] = src[i];
  }
  interrupts();
}

void getRuntimeParams(ChannelParams *dst)
{
  noInterrupts();
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    dst[i].minHighMs = g_params[i].minHighMs;
    dst[i].minLowMs  = g_params[i].minLowMs;
    dst[i].outHighMs = g_params[i].outHighMs;
    dst[i].outLowMs  = g_params[i].outLowMs;
  }
  interrupts();
}

// ------------------------------------------------------------
// EEPROM lesen/schreiben
// ------------------------------------------------------------
bool eepromReadAll(EepromData &data)
{
  EEPROM.get(0, data);

  if (data.magic != EEPROM_MAGIC)
  {
    return false;
  }

  if (data.version != EEPROM_VERSION)
  {
    return false;
  }

  uint16_t calc = crc16_ccitt((const uint8_t*)&data, sizeof(EepromData) - sizeof(uint16_t));
  if (calc != data.crc)
  {
    return false;
  }

  return true;
}

void eepromWriteAll(const EepromData &data)
{
  EEPROM.put(0, data);
}

bool saveParamsToEeprom(void)
{
  EepromData data;
  ChannelParams tmp[NUM_CHANNELS];

  getRuntimeParams(tmp);
  sanitizeParams(tmp);

  data.magic = EEPROM_MAGIC;
  data.version = EEPROM_VERSION;

  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    data.ch[i] = tmp[i];
  }

  data.crc = crc16_ccitt((const uint8_t*)&data, sizeof(EepromData) - sizeof(uint16_t));
  eepromWriteAll(data);
  return true;
}

bool loadParamsFromEeprom(void)
{
  EepromData data;
  if (!eepromReadAll(data))
  {
    return false;
  }

  ChannelParams tmp[NUM_CHANNELS];
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    tmp[i] = data.ch[i];
  }

  sanitizeParams(tmp);
  setRuntimeParams(tmp);
  return true;
}

// ------------------------------------------------------------
// GPIO Hilfsfunktionen
// ------------------------------------------------------------
static inline bool readLogicalInput(uint8_t ch)
{
  bool level = (digitalRead(g_inputHw[ch].pin) != LOW);
  if (g_inputHw[ch].invert)
  {
    level = !level;
  }
  return level;
}

static inline void writeLogicalOutput(uint8_t ch, bool logicalHigh)
{
  bool physicalHigh = logicalHigh;
  if (g_outputHw[ch].invert)
  {
    physicalHigh = !physicalHigh;
  }
  digitalWrite(g_outputHw[ch].pin, physicalHigh ? HIGH : LOW);
}

// ------------------------------------------------------------
// Initialisierung Kanäle
// ------------------------------------------------------------
void initInputChannel(uint8_t ch)
{
  if (g_inputHw[ch].usePullup)
  {
    pinMode(g_inputHw[ch].pin, INPUT_PULLUP);
  }
  else
  {
    pinMode(g_inputHw[ch].pin, INPUT);
  }

  bool initLevel = readLogicalInput(ch);

  g_inputState[ch].rawState = initLevel;
  g_inputState[ch].filteredState = initLevel;
  g_inputState[ch].stableRawTimeMs = 0;
  g_inputState[ch].risingCount = 0;
}

void initOutputChannel(uint8_t ch)
{
  pinMode(g_outputHw[ch].pin, OUTPUT);
  writeLogicalOutput(ch, false);

  g_outputState[ch].phase = OUT_IDLE;
  g_outputState[ch].phaseTimeMs = 0;
  g_outputState[ch].pendingPulses = 0;
}

// ------------------------------------------------------------
// Ausgangslogik
// ------------------------------------------------------------
static inline void queueOutputPulse(uint8_t ch)
{
  if (g_outputState[ch].pendingPulses < 0xFFFF)
  {
    g_outputState[ch].pendingPulses++;
  }
}

static inline void updateOutputChannel(uint8_t ch)
{
  ChannelParams p;
  p = g_params[ch];

  OutputPhase phase = g_outputState[ch].phase;
  uint16_t phaseTime = g_outputState[ch].phaseTimeMs;
  uint16_t pending = g_outputState[ch].pendingPulses;

  switch (phase)
  {
    case OUT_IDLE:
      writeLogicalOutput(ch, false);
      if (pending > 0)
      {
        g_outputState[ch].pendingPulses = pending - 1;
        g_outputState[ch].phase = OUT_HIGH_PHASE;
        g_outputState[ch].phaseTimeMs = 1;
        writeLogicalOutput(ch, true);
      }
      break;

    case OUT_HIGH_PHASE:
      if (phaseTime < 0xFFFF) { phaseTime++; }

      if (phaseTime >= p.outHighMs)
      {
        g_outputState[ch].phase = OUT_LOW_PHASE;
        g_outputState[ch].phaseTimeMs = 1;
        writeLogicalOutput(ch, false);
      }
      else
      {
        g_outputState[ch].phaseTimeMs = phaseTime;
      }
      break;

    case OUT_LOW_PHASE:
      if (phaseTime < 0xFFFF) { phaseTime++; }

      if (phaseTime >= p.outLowMs)
      {
        if (pending > 0)
        {
          g_outputState[ch].pendingPulses = pending - 1;
          g_outputState[ch].phase = OUT_HIGH_PHASE;
          g_outputState[ch].phaseTimeMs = 1;
          writeLogicalOutput(ch, true);
        }
        else
        {
          g_outputState[ch].phase = OUT_IDLE;
          g_outputState[ch].phaseTimeMs = 0;
          writeLogicalOutput(ch, false);
        }
      }
      else
      {
        g_outputState[ch].phaseTimeMs = phaseTime;
      }
      break;

    default:
      g_outputState[ch].phase = OUT_IDLE;
      g_outputState[ch].phaseTimeMs = 0;
      writeLogicalOutput(ch, false);
      break;
  }
}

// ------------------------------------------------------------
// Eingangslogik
// ------------------------------------------------------------
static inline void sampleInputChannel(uint8_t ch)
{
  ChannelParams p;
  p = g_params[ch];
  
  //p.minHighMs = g_params[ch].minHighMs;
  //p.minLowMs  = g_params[ch].minLowMs;
  //p.outHighMs = g_params[ch].outHighMs;
  //p.outLowMs  = g_params[ch].outLowMs;

  bool currentRaw = readLogicalInput(ch);
  bool rawState = g_inputState[ch].rawState;
  uint16_t stableTime = g_inputState[ch].stableRawTimeMs;
  bool filteredState = g_inputState[ch].filteredState;

  if (currentRaw == rawState)
  {
    if (stableTime < 0xFFFF)
    {
      stableTime++;
    }
  }
  else
  {
    rawState = currentRaw;
    stableTime = 1;
  }

  if (!filteredState)
  {
    if (rawState && (stableTime >= p.minHighMs))
    {
      filteredState = true;
      g_inputState[ch].risingCount++;
      queueOutputPulse(ch);
    }
  }
  else
  {
    if (!rawState && (stableTime >= p.minLowMs))
    {
      filteredState = false;
    }
  }

  g_inputState[ch].rawState = rawState;
  g_inputState[ch].stableRawTimeMs = stableTime;
  g_inputState[ch].filteredState = filteredState;
}

// ------------------------------------------------------------
// 1-ms-Service
// ------------------------------------------------------------
static inline void service1ms(void)
{
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++)
  {
    sampleInputChannel(ch);
  }

  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++)
  {
    updateOutputChannel(ch);
  }
}

// ------------------------------------------------------------
// Timer1: 1 ms
// 16 MHz / 64 = 250 kHz
// OCR1A = 249 => 1 ms
// ------------------------------------------------------------
void setupTimer1_1ms(void)
{
  noInterrupts();

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  OCR1A = 249;
  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11) | (1 << CS10);
  TIMSK1 |= (1 << OCIE1A);

  interrupts();
}

ISR(TIMER1_COMPA_vect)
{
  service1ms();
}

// ------------------------------------------------------------
// Hilfs-Ausgaben
// ------------------------------------------------------------
void printOneChannel(uint8_t ch, const ChannelParams &p)
{
  Serial.print(F("CH"));
  Serial.print(ch);
  Serial.print(F(": IN(high="));
  Serial.print(p.minHighMs);
  Serial.print(F("ms low="));
  Serial.print(p.minLowMs);
  Serial.print(F("ms) OUT(high="));
  Serial.print(p.outHighMs);
  Serial.print(F("ms low="));
  Serial.print(p.outLowMs);
  Serial.println(F("ms)"));
}

void cmdShow(void)
{
  ChannelParams tmp[NUM_CHANNELS];
  getRuntimeParams(tmp);

  Serial.println(F("RAM parameters:"));
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    printOneChannel(i, tmp[i]);
  }
}

void cmdtest()
{
 unsigned char ch;
 for(ch=0; ch<4 ;ch++)
   queueOutputPulse(ch);
}

void cmdShowEeprom(void)
{
  EepromData data;
  if (!eepromReadAll(data))
  {
    Serial.println(F("EEPROM invalid or empty"));
    return;
  }

  Serial.println(F("EEPROM parameters:"));
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    printOneChannel(i, data.ch[i]);
  }
}

void cmdCount(void)
{
  uint16_t cnt[NUM_CHANNELS];

  noInterrupts();
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    cnt[i] = g_inputState[i].risingCount;
  }
  interrupts();

  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    Serial.print(F("CH"));
    Serial.print(i);
    Serial.print(F(" count="));
    Serial.println(cnt[i]);
  }
}

void cmdResetCount(void)
{
  noInterrupts();
  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    g_inputState[i].risingCount = 0;
  }
  interrupts();

  Serial.println(F("OK counts reset"));
}

void printHelp(void)
{
  Serial.println(F("Commands:"));
  Serial.println(F("  help"));
  Serial.println(F("  show"));
  Serial.println(F("  showeeprom"));
  Serial.println(F("  defaults"));
  Serial.println(F("  load"));
  Serial.println(F("  save"));
  Serial.println(F("  set in <ch> <minHighMs> <minLowMs>"));
  Serial.println(F("  set out <ch> <highMs> <lowMs>"));
  Serial.println(F("  count"));
  Serial.println(F("  resetcount"));
  Serial.println(F("  status"));
  Serial.println(F("  test"));
}

// ------------------------------------------------------------
// Kommandoverarbeitung
// ------------------------------------------------------------
void handleCommand(char *line)
{
  // strtok verändert den String, deshalb direkt auf line arbeiten
  char *cmd = strtok(line, " ");
  if (cmd == NULL)
  {
    return;
  }

  if (strcmp(cmd, "help") == 0)
  {
    printHelp();
    return;
  }

  if (strcmp(cmd, "show") == 0)
  {
    cmdShow();
    return;
  }

  if (strcmp(cmd, "showeeprom") == 0)
  {
    cmdShowEeprom();
    return;
  }

  if (strcmp(cmd, "test") == 0)
  {
    cmdtest();
    return;
  }


  if (strcmp(cmd, "defaults") == 0)
  {
    ChannelParams tmp[NUM_CHANNELS];
    loadDefaultParams(tmp);
    sanitizeParams(tmp);
    setRuntimeParams(tmp);
    Serial.println(F("OK defaults loaded into RAM"));
    return;
  }

  if (strcmp(cmd, "load") == 0)
  {
    if (loadParamsFromEeprom())
    {
      Serial.println(F("OK loaded from EEPROM"));
    }
    else
    {
      Serial.println(F("ERR EEPROM invalid"));
    }
    return;
  }

  if (strcmp(cmd, "save") == 0)
  {
    saveParamsToEeprom();
    Serial.println(F("OK saved to EEPROM"));
    return;
  }

  if (strcmp(cmd, "count") == 0)
  {
    cmdCount();
    return;
  }

  if (strcmp(cmd, "resetcount") == 0)
  {
    cmdResetCount();
    return;
  }

  if (strcmp(cmd, "status") == 0)
  {
    cmdShow();
    cmdCount();
    return;
  }

  if (strcmp(cmd, "set") == 0)
  {
    char *what = strtok(NULL, " ");
    char *chStr = strtok(NULL, " ");
    char *aStr = strtok(NULL, " ");
    char *bStr = strtok(NULL, " ");

    if (!what || !chStr || !aStr || !bStr)
    {
      Serial.println(F("ERR syntax"));
      return;
    }

    int ch = atoi(chStr);
    long a = atol(aStr);
    long b = atol(bStr);

    if (ch < 0 || ch >= NUM_CHANNELS)
    {
      Serial.println(F("ERR invalid channel"));
      return;
    }

    if (a <= 0 || a > 65535 || b <= 0 || b > 65535)
    {
      Serial.println(F("ERR values must be 1..65535"));
      return;
    }

    ChannelParams tmp[NUM_CHANNELS];
    getRuntimeParams(tmp);

    if (strcmp(what, "in") == 0)
    {
      tmp[ch].minHighMs = (uint16_t)a;
      tmp[ch].minLowMs  = (uint16_t)b;
      sanitizeParams(tmp);
      setRuntimeParams(tmp);

      Serial.print(F("OK CH"));
      Serial.print(ch);
      Serial.print(F(" input set: high="));
      Serial.print(tmp[ch].minHighMs);
      Serial.print(F(" low="));
      Serial.println(tmp[ch].minLowMs);
      return;
    }

    if (strcmp(what, "out") == 0)
    {
      tmp[ch].outHighMs = (uint16_t)a;
      tmp[ch].outLowMs  = (uint16_t)b;
      sanitizeParams(tmp);
      setRuntimeParams(tmp);

      Serial.print(F("OK CH"));
      Serial.print(ch);
      Serial.print(F(" output set: high="));
      Serial.print(tmp[ch].outHighMs);
      Serial.print(F(" low="));
      Serial.println(tmp[ch].outLowMs);
      return;
    }

    Serial.println(F("ERR unknown set target"));
    return;
  }

  Serial.println(F("ERR unknown command"));
}

// ------------------------------------------------------------
// Serielle Eingabe lesen
// ------------------------------------------------------------
void serialTask(void)
{
  while (Serial.available() > 0)
  {
    char c = (char)Serial.read();

    if (c == '\r')
    {
      continue;
    }

    if (c == '\n')
    {
      g_cmdLine[g_cmdPos] = '\0';
      if (g_cmdPos > 0)
      {
        handleCommand(g_cmdLine);
      }
      g_cmdPos = 0;
      continue;
    }

    if (g_cmdPos < sizeof(g_cmdLine) - 1)
    {
      g_cmdLine[g_cmdPos++] = c;
    }
    else
    {
      // Überlauf: Zeile verwerfen
      g_cmdPos = 0;
      Serial.println(F("ERR line too long"));
    }
  }
}

// ------------------------------------------------------------
// Setup / Loop
// ------------------------------------------------------------
void setup(void)
{
  Serial.begin(115200);

  // Parameter initialisieren
  if (!loadParamsFromEeprom())
  {
    ChannelParams tmp[NUM_CHANNELS];
    loadDefaultParams(tmp);
    sanitizeParams(tmp);
    setRuntimeParams(tmp);
  }

  for (uint8_t i = 0; i < NUM_CHANNELS; i++)
  {
    initInputChannel(i);
    initOutputChannel(i);
  }

  setupTimer1_1ms();

  Serial.println(F("Start"));
  Serial.println(F("Type 'help'"));
}

void loop(void)
{
  serialTask();

  static unsigned long lastInfo = 0;
  if (millis() - lastInfo >= 1000)
  {
    lastInfo = millis();
    // optional stiller Betrieb, daher keine zyklische Ausgabe
  }
}