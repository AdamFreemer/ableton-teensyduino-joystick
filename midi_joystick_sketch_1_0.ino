///////////////////////////////////////////////////////////////////////////////////////
// MIDI Joystick Controller v2.2 //////////////////////////////////////////////////////
// Teensy 3.2 — USB MIDI + DIN MIDI out ///////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////
//
// Hardware:
//   A0 = Y-axis   (down=1, up=1023)  → Pitch Bend
//   A1 = X-axis   (left=1023, right=1) → CC1 (MIDI learnable)
//   A2 = AUX knob (CCW=1, CW=1023)    → CC3 (MIDI learnable)
//   Serial1 TX (pin 1) = DIN MIDI out via 220Ω resistor
//
// Teensyduino USB Type: "Serial + MIDI"
//
///////////////////////////////////////////////////////////////////////////////////////

#include <MIDI.h>

MIDI_CREATE_INSTANCE(HardwareSerial, Serial1, dinMIDI);

// ── Config ──────────────────────────────────────────────────────────────────────
const int MIDI_CHANNEL   = 1;
const int CC_X_AXIS      = 1;   // Ableton MIDI-learnable
const int CC_AUX_KNOB    = 3;   // Ableton MIDI-learnable

const int SMOOTH_SAMPLES = 12;
const int KNOB_DEADZONE  = 6;   // raw ADC jitter filter for CC axes
const int CENTER_DEADZONE = 40; // joystick center snap zone (both X and Y)

// ── Pitch Bend axis (Y) ────────────────────────────────────────────────────────
struct PitchBendAxis {
  int  pin;
  bool invert;
  long smoothTotal;
  int  smoothBuffer[16];
  int  smoothIndex;
  int  lastPitchBend;
};

PitchBendAxis yAxis = { A0, false, 0, {}, 0, 0 };

// ── CC axes (X + AUX knob) ─────────────────────────────────────────────────────
struct CCAxis {
  int  pin;
  int  ccNumber;
  bool invert;
  bool hasCenter;       // true = joystick (snap to 64 at center), false = knob
  long smoothTotal;
  int  smoothBuffer[16];
  int  smoothIndex;
  int  lastRawSmoothed;
  int  lastMidiValue;
};

CCAxis ccAxes[] = {
  { A1, CC_X_AXIS,   true,  true,  0, {}, 0, -1, -1 },  // X: invert, center snap
  { A2, CC_AUX_KNOB, false, false, 0, {}, 0, -1, -1 },  // AUX: no invert, no center
};
const int NUM_CC = sizeof(ccAxes) / sizeof(ccAxes[0]);

// ── Smoothing ───────────────────────────────────────────────────────────────────

int readSmoothed(int pin, long &total, int *buf, int &idx) {
  total -= buf[idx];
  int raw = analogRead(pin);
  buf[idx] = raw;
  total += raw;
  idx = (idx + 1) % SMOOTH_SAMPLES;
  return (int)(total / SMOOTH_SAMPLES);
}

// ── Init ────────────────────────────────────────────────────────────────────────

void initPitchBend(PitchBendAxis &a) {
  int reading = analogRead(a.pin);
  for (int i = 0; i < SMOOTH_SAMPLES; i++) a.smoothBuffer[i] = reading;
  a.smoothTotal = (long)reading * SMOOTH_SAMPLES;
  a.smoothIndex = 0;
  a.lastPitchBend = 0;
}

void initCC(CCAxis &a) {
  int reading = analogRead(a.pin);
  for (int i = 0; i < SMOOTH_SAMPLES; i++) a.smoothBuffer[i] = reading;
  a.smoothTotal = (long)reading * SMOOTH_SAMPLES;
  a.smoothIndex = 0;
  a.lastRawSmoothed = reading;
  a.lastMidiValue = -1;
}

// ── Process Y axis → Pitch Bend ─────────────────────────────────────────────────

void processPitchBend(PitchBendAxis &a) {
  int smoothed = readSmoothed(a.pin, a.smoothTotal, a.smoothBuffer, a.smoothIndex);

  if (a.invert) smoothed = 1023 - smoothed;

  int centered = smoothed - 512;
  int pitchBend;

  if (abs(centered) <= CENTER_DEADZONE) {
    pitchBend = 0;
  } else if (centered > 0) {
    pitchBend = map(centered, CENTER_DEADZONE, 511, 0, 8191);
  } else {
    pitchBend = map(centered, -CENTER_DEADZONE, -512, 0, -8192);
  }

  pitchBend = constrain(pitchBend, -8192, 8191);

  if (pitchBend != a.lastPitchBend) {
    a.lastPitchBend = pitchBend;
    usbMIDI.sendPitchBend(pitchBend, MIDI_CHANNEL);
    dinMIDI.sendPitchBend(pitchBend, MIDI_CHANNEL);
  }
}

// ── Process X / AUX → CC ───────────────────────────────────────────────────────

void processCC(CCAxis &a) {
  int smoothed = readSmoothed(a.pin, a.smoothTotal, a.smoothBuffer, a.smoothIndex);

  if (abs(smoothed - a.lastRawSmoothed) < KNOB_DEADZONE) return;
  a.lastRawSmoothed = smoothed;

  if (a.invert) smoothed = 1023 - smoothed;

  int midi7;

  if (a.hasCenter) {
    // Joystick: center dead zone snaps to 64
    int centered = smoothed - 512;
    if (abs(centered) <= CENTER_DEADZONE) {
      midi7 = 64;
    } else if (centered > 0) {
      midi7 = map(centered, CENTER_DEADZONE, 511, 65, 127);
    } else {
      midi7 = map(centered, -CENTER_DEADZONE, -512, 63, 0);
    }
  } else {
    // Knob: full 0-127 range, no center
    midi7 = smoothed >> 3;
  }

  midi7 = constrain(midi7, 0, 127);

  if (midi7 != a.lastMidiValue) {
    a.lastMidiValue = midi7;
    usbMIDI.sendControlChange(a.ccNumber, midi7, MIDI_CHANNEL);
    dinMIDI.sendControlChange(a.ccNumber, midi7, MIDI_CHANNEL);
  }
}

// ── Setup & Loop ────────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  analogReadResolution(10);
  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);

  dinMIDI.begin(MIDI_CHANNEL_OMNI);
  initPitchBend(yAxis);
  for (int i = 0; i < NUM_CC; i++) initCC(ccAxes[i]);

  Serial.println("MIDI Joystick v2.2 ready");
  Serial.println("Y=PitchBend  X=CC1  AUX=CC3");
}

void loop() {
  processPitchBend(yAxis);
  for (int i = 0; i < NUM_CC; i++) processCC(ccAxes[i]);

  usbMIDI.send_now();
  while (usbMIDI.read()) {}

  delay(1);
}
