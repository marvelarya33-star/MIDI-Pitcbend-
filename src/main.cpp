#include <Arduino.h>
#include "USBAPI.h"
#include "PluggableUSB.h"
#include "MIDIUSB.h"
#include <stm32f1xx.h>

// ==================================================
// MIDI-ku-Kopi
// Angelet XTS690 - STM32F103C8T6
// 61 KEY + PANEL TOGGLE + USB LED
// VOLUME POT + PITCH BEND X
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
const uint32_t JOY_X = PB1;

// MIDI SETTINGS
const uint8_t MIDI_CHANNEL = 0;
const uint8_t VELOCITY = 100;
const uint8_t FIRST_KEY_NOTE = 36;
const uint8_t FIRST_PANEL_CC = 20;
const uint8_t VOLUME_CC = 7;
const uint8_t DEBOUNCE_LIMIT = 5;

const bool POT_INVERT = false;
const int POT_RAW_HYSTERESIS = 20;

// PITCH SETTINGS
const int PITCH_DEAD_ZONE = 45;
const int PITCH_THRESHOLD = 48;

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

int joyCenter = 2048;
int lastPitchBend = -1;

bool midiDirty = false;

// ==================================================
// MIDI FUNCTIONS
// ==================================================

void sendNoteOn(uint8_t note) {
    if (note > 127) return;
    midiEventPacket_t packet = {0x09, (uint8_t)(0x90 | MIDI_CHANNEL), note, VELOCITY};
    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

void sendNoteOff(uint8_t note) {
    if (note > 127) return;
    midiEventPacket_t packet = {0x08, (uint8_t)(0x80 | MIDI_CHANNEL), note, 0};
    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

void sendControlChange(uint8_t cc, uint8_t value) {
    if (cc > 127) return;
    midiEventPacket_t packet = {0x0B, (uint8_t)(0xB0 | MIDI_CHANNEL), cc, constrain(value, (uint8_t)0, (uint8_t)127)};
    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

void sendPitchBend(int value) {
    value = constrain(value, 0, 16383);
    uint8_t lsb = value & 0x7F;
    uint8_t msb = (value >> 7) & 0x7F;
    midiEventPacket_t packet = {0x0E, (uint8_t)(0xE0 | MIDI_CHANNEL), lsb, msb};
    MidiUSB.sendMIDI(packet);
    midiDirty = true;
}

// ==================================================
// ANALOG & CALIBRATION
// ==================================================

int readAnalogAverage(uint32_t pin, uint8_t samples = 16) {
    uint32_t total = 0;
    for (uint8_t i = 0; i < samples; i++) {
        total += analogRead(pin);
    }
    return (int)(total / samples);
}

void setupPitchBend() {
    pinMode(JOY_X, INPUT_ANALOG);
    long total = 0;

    // Joystick must be centered during startup calibration
    for (int i = 0; i < 100; i++) {
        total += analogRead(JOY_X);
        delay(2);
    }
    joyCenter = (int)(total / 100);
    lastPitchBend = -1;
}

void scanPitchBend() {
    int joyX = constrain(analogRead(JOY_X), 0, 4095);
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

    if (lastPitchBend < 0 || abs(bendValue - lastPitchBend) >= PITCH_THRESHOLD) {
        sendPitchBend(bendValue);
        lastPitchBend = bendValue;
    }
}

void scanPotentiometer() {
    int raw = readAnalogAverage(POT_PIN, 16);
    filteredPot += ((float)raw - filteredPot) * 0.25f;
    int smoothedRaw = (int)(filteredPot + 0.5f);

    if (lastStablePotRaw >= 0 && abs(smoothedRaw - lastStablePotRaw) < POT_RAW_HYSTERESIS) {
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
// MATRIX SETUP & SINGLE-PASS SCAN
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

void scanMatrices() {
    for (uint8_t r = 0; r < 8; r++) {
        pinMode(rowPins[r], OUTPUT_OPEN_DRAIN);
        digitalWrite(rowPins[r], LOW);
        delayMicroseconds(100);

        for (uint8_t c = 0; c < 8; c++) {
            // 1. Key matrix (61 keys)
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

            // 2. Panel matrix (toggle CC buttons)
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
                    sendControlChange(cc, panelToggleState[r][c] ? 127 : 0);
                }
            }
        }

        pinMode(rowPins[r], INPUT_PULLUP);
    }
}

void updateUSBLED() {
    digitalWrite(USB_LED_PIN, USB_Running() ? HIGH : LOW);
}

// ==================================================
// SETUP & MAIN LOOP
// ==================================================

void setup() {
    pinMode(USB_LED_PIN, OUTPUT);
    digitalWrite(USB_LED_PIN, LOW);

    analogReadResolution(12);
    pinMode(POT_PIN, INPUT_ANALOG);

    MidiUSB.available();
    USB_Begin();

    while (!USB_Running()) {
        digitalWrite(USB_LED_PIN, LOW);
        delay(5);
    }

    setupMatrix();

    int initialPot = readAnalogAverage(POT_PIN, 16);
    filteredPot = (float)initialPot;
    lastStablePotRaw = initialPot;
    lastPotValue = -1;

    setupPitchBend();

    midiDirty = true;
    MidiUSB.flush();
    midiDirty = false;
}

void loop() {
    midiEventPacket_t packet;
    do {
        packet = MidiUSB.read();
    } while (packet.header != 0);

    scanMatrices();
    scanPotentiometer();
    scanPitchBend();

    if (midiDirty) {
        MidiUSB.flush();
        midiDirty = false;
    }

    updateUSBLED();
    delay(1);
}
