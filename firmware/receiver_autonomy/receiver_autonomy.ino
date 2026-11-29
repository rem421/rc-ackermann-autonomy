/*
 * Low-level real-time actuation & fail-safe firmware for Arduino Nano / Pro Mini (ATmega328P)
 * 1:10 Ackermann RC Car (ROS 2 Jazzy + Raspberry Pi 5)
 *
 * Pinout (compatible with Engineering Thesis receiver.ino):
 *   - Pin D2 : ESC throttle PWM (channel_1, 1000..2000 us, neutral 1500 us)
 *   - Pin D3 : Steering servo PWM (channel_2, 1150..1850 us, center 1500 us)
 *   - Pin D4 : AUX PWM channel_3
 *   - Pin D5 : AUX PWM channel_4
 *   - Pin D6 : Digital AUX1 status output (HIGH when AUTO mode active)
 *   - Pin D7 : Digital AUX2 output
 *   - Pin D8 : Digital AUX3 output
 *   - Pin A0 : Digital AUX4 output
 *   - Pin D13 (LED_BUILTIN): ON = active UART stream, slow blink = safe STOP/watchdog
 *   - Optional NRF24L01+ (set ENABLE_NRF24_RADIO 1): CE=D9, CSN=D10, SPI=D11/D12/D13
 *   - USB UART (115200 bps): Framed ASCII "<v,delta>\n" from RPi5 serial_bridge_node
 */

#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// Set to 1 once the RC transmitter is repaired and NRF24L01+ is wired to D9/D10/SPI.
#define ENABLE_NRF24_RADIO 0

#if ENABLE_NRF24_RADIO
  #include <SPI.h>
  #include <nRF24L01.h>
  #include <RF24.h>
#endif

// --- User-tunable safety and calibration constants ---

// Set true while the RC transmitter is unavailable (allows ROS 2 keyboard/autonomy
// over UART protected by the 500 ms UART watchdog). Set false on a track when a working
// RC transmitter must be present at all times as a hardware fail-safe.
#define ALLOW_AUTONOMOUS_WITHOUT_RADIO true

// Motor phase wires swapped so >1500 us drives forward cleanly
#define INVERT_THROTTLE false
#define INVERT_STEER    false

const float MAX_SPEED_MPS = 1.0f;   // Maps +/-MAX_SPEED_MPS to indoor ESC limits below
const float MAX_STEER_RAD = 0.50f;  // Maps +/-MAX_STEER_RAD to SERVO_MIN_US..SERVO_MAX_US

// Deadband-compensated gentle indoor ESC limits (Hobbywing WP 10BL120 G2 on 4S LiPo,
// empirically measured deadband kick-in at ~1560 us / ~1440 us)
const int PWM_NEUTRAL_US  = 1500;
const int ESC_FWD_MIN_US  = 1554;   // Edge of positive deadband
const int ESC_FWD_MAX_US  = 1610;   // Gentle indoor max
const int ESC_REV_MIN_US  = 1446;   // Edge of negative deadband
const int ESC_REV_MAX_US  = 1390;   // Gentle indoor max

// Restored original working servo limits
const int SERVO_MIN_US    = 1150;
const int SERVO_MAX_US    = 1850;

const unsigned long RADIO_TIMEOUT_MS = 500;
const unsigned long UART_TIMEOUT_MS  = 500;

#if ENABLE_NRF24_RADIO
// Fixed NRF24L01+ pipe address matching transmitter.ino (was mismatched 0xE8E8F0F0E1LL)
const uint64_t pipeIn = 0x421DEF2137LL;
RF24 radio(9, 10);
bool radioPresent = false;
#endif

struct ReceivedData {
  byte throttle;  // ch1 -> D2 (ESC)
  byte steer;     // ch2 -> D3 (Servo)
  byte pot1;      // ch3 -> D4
  byte pot2;      // ch4 -> D5
  byte aux1;      // ch5 -> toggle_1: 0 = MANUAL, 1 = AUTO
  byte aux2;
  byte aux3;
  byte aux4;
};

ReceivedData rfData;

Servo escChannel;
Servo steerChannel;
Servo auxPwm3;
Servo auxPwm4;

unsigned long lastRadioMs = 0;
unsigned long lastUartMs  = 0;

float uartCmdV     = 0.0f;
float uartCmdDelta = 0.0f;

// Non-blocking UART frame buffer for "<v,delta>\n"
char rxBuf[40];
uint8_t rxIdx = 0;
bool inFrame = false;

void resetRadioData() {
  rfData.throttle = 127;
  rfData.steer    = 127;
  rfData.pot1     = 127;
  rfData.pot2     = 127;
  rfData.aux1     = 0;
  rfData.aux2     = 0;
  rfData.aux3     = 0;
  rfData.aux4     = 0;
}

int mapFloatToPwm(float val, float maxAbs, int minUs, int maxUs, bool invert) {
  if (val > maxAbs) val = maxAbs;
  if (val < -maxAbs) val = -maxAbs;
  if (invert) val = -val;
  float norm = (val + maxAbs) / (2.0f * maxAbs);  // 0.0 .. 1.0
  return minUs + (int)(norm * (float)(maxUs - minUs) + 0.5f);
}

// Piecewise-linear ESC mapping with neutral deadband compensation
int mapSpeedToEscPwm(float v) {
  if (INVERT_THROTTLE) v = -v;
  if (v > MAX_SPEED_MPS) v = MAX_SPEED_MPS;
  if (v < -MAX_SPEED_MPS) v = -MAX_SPEED_MPS;

  if (v > 0.02f) {
    float frac = (v - 0.02f) / (MAX_SPEED_MPS - 0.02f);
    return ESC_FWD_MIN_US + (int)(frac * (float)(ESC_FWD_MAX_US - ESC_FWD_MIN_US) + 0.5f);
  }
  if (v < -0.02f) {
    float frac = (-v - 0.02f) / (MAX_SPEED_MPS - 0.02f);
    return ESC_REV_MIN_US - (int)(frac * (float)(ESC_REV_MIN_US - ESC_REV_MAX_US) + 0.5f);
  }
  return PWM_NEUTRAL_US;
}

void pollRadio() {
#if ENABLE_NRF24_RADIO
  if (!radioPresent) {
    return;
  }
  uint8_t reads = 0;
  while (radio.available() && reads < 4) {
    radio.read(&rfData, sizeof(ReceivedData));
    lastRadioMs = millis();
    ++reads;
  }
#endif
}

void pollUart() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '<') {
      inFrame = true;
      rxIdx = 0;
    } else if (c == '>' && inFrame) {
      rxBuf[rxIdx] = '\0';
      inFrame = false;
      char *comma = strchr(rxBuf, ',');
      if (comma != NULL) {
        *comma = '\0';
        uartCmdV     = atof(rxBuf);
        uartCmdDelta = atof(comma + 1);
        lastUartMs   = millis();
      }
    } else if (inFrame) {
      if (rxIdx < sizeof(rxBuf) - 1) {
        rxBuf[rxIdx++] = c;
      } else {
        // Buffer overflow protection: discard malformed frame
        inFrame = false;
        rxIdx = 0;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  escChannel.attach(2);
  steerChannel.attach(3);
  auxPwm3.attach(4);
  auxPwm4.attach(5);

  // Immediately output safe neutral pulses on boot
  escChannel.writeMicroseconds(PWM_NEUTRAL_US);
  steerChannel.writeMicroseconds(PWM_NEUTRAL_US);
  auxPwm3.writeMicroseconds(PWM_NEUTRAL_US);
  auxPwm4.writeMicroseconds(PWM_NEUTRAL_US);

  pinMode(6, OUTPUT);
  pinMode(7, OUTPUT);
  pinMode(8, OUTPUT);
  pinMode(A0, OUTPUT);
#if !ENABLE_NRF24_RADIO
  pinMode(LED_BUILTIN, OUTPUT);
#endif

  resetRadioData();

#if ENABLE_NRF24_RADIO
  radioPresent = radio.begin();
  if (radioPresent) {
    radio.setAutoAck(false);
    radio.setDataRate(RF24_250KBPS);
    radio.openReadingPipe(1, pipeIn);
    radio.startListening();
  }
#endif
}

void loop() {
  pollRadio();
  pollUart();

  unsigned long now = millis();
  bool radioAlive = (lastRadioMs > 0) && ((now - lastRadioMs) <= RADIO_TIMEOUT_MS);
  bool uartAlive  = (lastUartMs  > 0) && ((now - lastUartMs)  <= UART_TIMEOUT_MS);

  int throttleUs = PWM_NEUTRAL_US;
  int steerUs    = PWM_NEUTRAL_US;
  bool autoActive = false;

  if (radioAlive) {
    if (rfData.aux1 == 0) {
      // MANUAL MODE: RC pilot has absolute priority
      throttleUs = map(rfData.throttle, 0, 255, 1000, 2000);
      steerUs    = map(rfData.steer,    0, 255, SERVO_MIN_US, SERVO_MAX_US);
      autoActive = false;
    } else {
      // AUTO MODE enabled by pilot AUX1 switch
      autoActive = true;
      if (uartAlive) {
        throttleUs = mapSpeedToEscPwm(uartCmdV);
        steerUs    = mapFloatToPwm(uartCmdDelta, MAX_STEER_RAD, SERVO_MIN_US, SERVO_MAX_US, INVERT_STEER);
      }
    }
    auxPwm3.writeMicroseconds(map(rfData.pot1, 0, 255, 1000, 2000));
    auxPwm4.writeMicroseconds(map(rfData.pot2, 0, 255, 1000, 2000));
  } else {
    resetRadioData();
    if (ALLOW_AUTONOMOUS_WITHOUT_RADIO && uartAlive) {
      // Bench / ROS 2 keyboard teleop mode without RC transmitter (500 ms UART watchdog active)
      autoActive = true;
      throttleUs = mapSpeedToEscPwm(uartCmdV);
      steerUs    = mapFloatToPwm(uartCmdDelta, MAX_STEER_RAD, SERVO_MIN_US, SERVO_MAX_US, INVERT_STEER);
    } else {
      // Fail-safe STOP: both radio and UART inactive (or radio required)
      throttleUs = PWM_NEUTRAL_US;
      steerUs    = PWM_NEUTRAL_US;
      autoActive = false;
    }
  }

  escChannel.writeMicroseconds(throttleUs);
  steerChannel.writeMicroseconds(steerUs);

  digitalWrite(6, autoActive ? HIGH : LOW);
  digitalWrite(7, rfData.aux2 == 1 ? HIGH : LOW);
  digitalWrite(8, rfData.aux3 == 1 ? HIGH : LOW);
  digitalWrite(A0, rfData.aux4 == 1 ? HIGH : LOW);

#if !ENABLE_NRF24_RADIO
  // Visual status on Arduino Nano LED (D13): solid ON = live ROS 2 UART, slow blink = watchdog STOP
  if (autoActive) {
    digitalWrite(LED_BUILTIN, HIGH);
  } else {
    digitalWrite(LED_BUILTIN, ((now / 500) % 2 == 0) ? HIGH : LOW);
  }
#endif
}
