#include <Arduino.h>
#include "USBAPI.h"
#include "PluggableUSB.h"
#include "MIDIUSB.h"
#include <stm32f1xx.h>

// ==================================================
// MIDI-ku-Kopi
// Angelet XTS690 - STM32F103C8T6
// 61 KEY + PANEL TOGGLE + USB LED
// VOLUME POT + PITCH BEND + MODULATION
// ==================================================

// KEY MATRIX
const uint32_t rowPins[8] = {
    PC13, PC14, PC15, PA0,
    PA1, PA2, PA3, PA4
};

const uint32_t keyColPins[8] = {
    PA15, PB3, PB4, PB5,
    PB6, PB7, PB8, PB9
};

// PANEL MATRIX
const uint32_t panelColPins[8] = {
    PB12, PB13, PB14, PB15,
    PA8, PA9, PA10, PB11
};

// LED & ANALOG
const uint32_t USB_LED_PIN = PA7;
const uint32_t POT_PIN = PA5;

// JOYSTICK
const uint32_t JOY_X = PB1;  // PITCH BEND
const uint32_t JOY_Y = PB0;  // MODULATION

// MIDI SETTINGS
const uint8_t MIDI_CHANNEL = 0;
const uint8_t VELOCITY = 100;
const uint8_t FIRST_KEY_NOTE = 36;
const uint8_t FIRST_PANEL_CC = 20;
const uint8_t VOLUME_CC = 7;
const uint8_t MODULATION_CC = 1;
const uint8_t DEBOUNCE_LIMIT = 5;
const uint32_t USB_WAIT_TIMEOUT_MS = 3000;

const bool POT_INVERT = false;
const int POT_RAW_HYSTERESIS = 8;

// PITCH SETTINGS (PB1)
const int PITCH_CENTER_OFFSET = 0;
const int PITCH_DEAD_ZONE = 45;
const int PITCH_THRESHOLD = 48;

// MODULATION SETTINGS (PB0)
// Diperkecil agar gerakan tuas terasa penuh (0..127)
// dan tetap meredam jitter tanpa kedip
const int MOD_CENTER_OFFSET = 0;
const int MOD_DEAD_ZONE = 20;
const int MOD_THRESHOLD = 3;

// ==================================================
// GLOBAL STATUS
// ==================================================

uint8_t keyDebounce[8][8] = {};
bool keyState[8][8] = {};

uint8_t panelDebounce[8][8] = {};
bool panelState[8][8] = {};
bool panelToggleState[8][8] = {};

float filteredPot = 0.0f;
int lastStablePotRaw = -1000;
int lastPotValue = -1;

float filteredJoyX = 2048.0f;
float filteredJoyY = 2048.0f;

int joyCenter = 2048;
int modCenter = 2048;

int lastPitchBend = -1;
int lastModValue = -1;

bool midiDirty = false;
bool usbWasRunning = false;

// ==================================================
// MIDI FUNCTIONS
// ==================================================

void sendNoteOn(uint8_t note) {
    if (note > 127) return;

    midiEventPacket_t packet = {
        0x09, (uint8_t)(0x90 | (MIDI_CHANNEL & 0x0F)), note, VELOCITY
    };

    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

void sendNoteOff(uint8_t note) {
    if (note > 127) return;

    midiEventPacket_t packet = {
        0x08, (uint8_t)(0x80 | (MIDI_CHANNEL & 0x0F)), note, 0
    };

    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

void sendControlChange(uint8_t cc, uint8_t value) {
    if (cc > 127) return;

    midiEventPacket_t packet = {
        0x0B,
        (uint8_t)(0xB0 | (MIDI_CHANNEL & 0x0F)),
        cc,
        (uint8_t)constrain(value, (uint8_t)0, (uint8_t)127)
    };

    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

void sendPitchBend(int value) {
    value = constrain(value, 0, 16383);

    uint8_t lsb = value & 0x7F;
    uint8_t msb = (value >> 7) & 0x7F;

    midiEventPacket_t packet = {
        0x0E, (uint8_t)(0xE0 | (MIDI_CHANNEL & 0x0F)), lsb, msb
    };

    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

// ==================================================
// ANALOG & CALIBRATION
// ==================================================

int readAnalogAverage(uint32_t pin, uint8_t samples = 16) {
    if (samples == 0) samples = 1;
    uint32_t total = 0;

    for (uint8_t i = 0; i < samples; i++) {
        total += analogRead(pin);
    }

    return (int)(total / samples);
}

void setupPitchBend() {
    pinMode(JOY_X, INPUT_ANALOG);
    delay(20);

    long total = 0;
    for (int i = 0; i < 150; i++) {
        total += analogRead(JOY_X);
        delay(2);
    }

    joyCenter = constrain((int)(total / 150) + PITCH_CENTER_OFFSET, 100, 3995);
    filteredJoyX = (float)joyCenter;
    lastPitchBend = -1;
}

void setupModulation() {
    pinMode(JOY_Y, INPUT_ANALOG);
    delay(20);

    long total = 0;
    for (int i = 0; i < 150; i++) {
        total += analogRead(JOY_Y);
        delay(2);
    }

    modCenter = constrain((int)(total / 150) + MOD_CENTER_OFFSET, 100, 3995);
    filteredJoyY = (float)modCenter;
    lastModValue = -1;
}

// ==================================================
// PITCH BEND SCAN - PB1
// ==================================================

void scanPitchBend() {
    int rawX = constrain(readAnalogAverage(JOY_X, 8), 0, 4095);
    filteredJoyX += ((float)rawX - filteredJoyX) * 0.35f;
    int joyX = constrain((int)(filteredJoyX + 0.5f), 0, 4095);

    int difference = joyX - joyCenter;
    int bendValue;

    if (abs(difference) <= PITCH_DEAD_ZONE) {
        bendValue = 8192;
    } else if (difference < 0) {
        int lowerLimit = max(1, joyCenter - PITCH_DEAD_ZONE);
        bendValue = map(joyX, 0, lowerLimit, 0, 8192);
    } else {
        int upperLimit = min(4094, joyCenter + PITCH_DEAD_ZONE);
        bendValue = map(joyX, upperLimit, 4095, 8192, 16383);
    }

    bendValue = constrain(bendValue, 0, 16383);

    if (lastPitchBend < 0 ||
        abs(bendValue - lastPitchBend) >= PITCH_THRESHOLD) {

        sendPitchBend(bendValue);
        lastPitchBend = bendValue;
    }
}

// ==================================================
// MODULATION SCAN - PB0 / MIDI CC1
// ==================================================

void scanModulation() {
    int rawY = constrain(readAnalogAverage(JOY_Y, 12), 0, 4095);
    filteredJoyY += ((float)rawY - filteredJoyY) * 0.30f;
    int joyY = constrain((int)(filteredJoyY + 0.5f), 0, 4095);

    int difference = joyY - modCenter;
    int modValue = 0;

    // Posisi tengah/standby dan arah berlawanan = modulation 0
    if (difference > MOD_DEAD_ZONE) {
        int startPoint = min(4094, modCenter + MOD_DEAD_ZONE);
        modValue = map(joyY, startPoint, 4095, 0, 127);
    }

    modValue = constrain(modValue, 0, 127);

    // Kunci nilai ke 0 saat berada di dalam zona standby agar tidak jitter
    if (modValue == 0 && lastModValue != 0) {
        sendControlChange(MODULATION_CC, 0);
        lastModValue = 0;
        return;
    }

    if (modValue > 0 &&
        (lastModValue < 0 || abs(modValue - lastModValue) >= MOD_THRESHOLD)) {

        sendControlChange(MODULATION_CC, (uint8_t)modValue);
        lastModValue = modValue;
    }
}

// ==================================================
// VOLUME POTENTIOMETER - PA5 / CC7
// ==================================================

void scanPotentiometer() {
    int raw = readAnalogAverage(POT_PIN, 16);

    filteredPot += ((float)raw - filteredPot) * 0.35f;
    int smoothedRaw = (int)(filteredPot + 0.5f);

    if (lastStablePotRaw >= 0 &&
        abs(smoothedRaw - lastStablePotRaw) < POT_RAW_HYSTERESIS) {
        return;
    }

    lastStablePotRaw = smoothedRaw;

    float normalized = constrain((float)smoothedRaw / 4095.0f, 0.0f, 1.0f);

    if (POT_INVERT) {
        normalized = 1.0f - normalized;
    }

    int volumeValue = constrain((int)(normalized * 127.0f + 0.5f), 0, 127);

    if (lastPotValue < 0 || volumeValue != lastPotValue) {
        sendControlChange(VOLUME_CC, (uint8_t)volumeValue);
        lastPotValue = volumeValue;
    }
}

// ==================================================
// MATRIX SETUP
// ==================================================

void setupMatrix() {
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;

    // Disable JTAG, preserve SWD
    AFIO->MAPR = (AFIO->MAPR & ~(0x7UL << 24)) | (0x2UL << 24);

    for (uint8_t r = 0; r < 8; r++) {
        pinMode(rowPins[r], INPUT_PULLUP);
    }

    for (uint8_t c = 0; c < 8; c++) {
        pinMode(keyColPins[c], INPUT_PULLUP);
        pinMode(panelColPins[c], INPUT_PULLUP);
    }
}

// ==================================================
// MATRIX SCAN
// ==================================================

void scanMatrices() {
    for (uint8_t r = 0; r < 8; r++) {
        pinMode(rowPins[r], OUTPUT_OPEN_DRAIN);
        digitalWrite(rowPins[r], LOW);
        delayMicroseconds(100);

        for (uint8_t c = 0; c < 8; c++) {

            // 1. KEY MATRIX - 61 KEYS
            uint8_t keyIndex = (r * 8) + c;

            if (keyIndex < 61) {
                bool pressed = (digitalRead(keyColPins[c]) == LOW);

                if (pressed == keyState[r][c]) {
                    keyDebounce[r][c] = 0;
                } else if (++keyDebounce[r][c] >= DEBOUNCE_LIMIT) {
                    keyState[r][c] = pressed;
                    keyDebounce[r][c] = 0;

                    uint8_t note = FIRST_KEY_NOTE + keyIndex;

                    if (pressed) sendNoteOn(note);
                    else sendNoteOff(note);
                }
            }

            // 2. PANEL MATRIX - TOGGLE CC
            bool pPressed = (digitalRead(panelColPins[c]) == LOW);

            if (pPressed == panelState[r][c]) {
                panelDebounce[r][c] = 0;
            } else if (++panelDebounce[r][c] >= DEBOUNCE_LIMIT) {
                panelState[r][c] = pPressed;
                panelDebounce[r][c] = 0;

                if (pPressed) {
                    panelToggleState[r][c] = !panelToggleState[r][c];

                    uint8_t buttonIndex = (r * 8) + c;
                    uint8_t cc = FIRST_PANEL_CC + buttonIndex;

                    sendControlChange(
                        cc,
                        panelToggleState[r][c] ? 127 : 0
                    );
                }
            }
        }

        pinMode(rowPins[r], INPUT_PULLUP);
    }
}

// ==================================================
// USB LED
// ==================================================

void updateUSBLED() {
    digitalWrite(USB_LED_PIN, USB_Running() ? HIGH : LOW);
}

// ==================================================
// SETUP
// ==================================================

void setup() {
    pinMode(USB_LED_PIN, OUTPUT);
    digitalWrite(USB_LED_PIN, LOW);

    analogReadResolution(12);
    pinMode(POT_PIN, INPUT_ANALOG);

    MidiUSB.available();
    USB_Begin();

    uint32_t usbWaitStart = millis();
    while (!USB_Running() && (millis() - usbWaitStart < USB_WAIT_TIMEOUT_MS)) {
        digitalWrite(USB_LED_PIN, LOW);
        delay(10);
    }

    setupMatrix();

    int initialPot = readAnalogAverage(POT_PIN, 16);
    filteredPot = (float)initialPot;
    lastStablePotRaw = initialPot;
    lastPotValue = -1;

    // PITCH BEND PB1
    setupPitchBend();

    // MODULATION PB0
    setupModulation();

    usbWasRunning = USB_Running();

    if (usbWasRunning) {
        midiDirty = true;
        MidiUSB.flush();
        midiDirty = false;
    }
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {
    midiEventPacket_t packet;

    do {
        packet = MidiUSB.read();
    } while (packet.header != 0);

    bool usbNowRunning = USB_Running();
    if (usbNowRunning && !usbWasRunning) {
        lastPotValue = -1;
        lastStablePotRaw = -1000;
        lastPitchBend = -1;
        lastModValue = -1;
    }
    usbWasRunning = usbNowRunning;

    scanMatrices();
    scanPotentiometer();
    scanPitchBend();
    scanModulation();

    if (midiDirty && usbNowRunning) {
        MidiUSB.flush();
        midiDirty = false;
    }

    updateUSBLED();
    delay(1);
}
