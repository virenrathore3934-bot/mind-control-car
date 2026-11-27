// BioAmp EXG Pill reader: Arduino Nano
//
// Reads the BioAmp output on A0 at 500 samples per second and sends each
// reading (0-1023) as one line over USB to the laptop at 115200 baud.
//
// Wiring: BioAmp VCC -> 5V, GND -> GND, OUT -> A0
// SAFETY: the laptop must run on battery (charger unplugged) while the
// electrodes are on someone's body.
//
// Tip: open Tools > Serial Plotter (115200 baud) to see the raw signal.

const unsigned long SAMPLE_RATE = 500;
const unsigned long INTERVAL_US = 1000000UL / SAMPLE_RATE;
unsigned long lastSample = 0;

void setup() {
  Serial.begin(115200);
  lastSample = micros();
}

void loop() {
  unsigned long now = micros();
  if (now - lastSample >= INTERVAL_US) {
    lastSample += INTERVAL_US;
    Serial.println(analogRead(A0));
  }
}
