/*
 * Sensor check - prints the 5 raw QTR readings (0..1023) 10 times a second.
 * Use it BEFORE the main firmware:
 *   1. Robot switch OFF, USB plugged in, open Serial Monitor at 115200 baud.
 *   2. Hold the sensor bar about 5 mm above white floor, then above the black line.
 *      Black should read HIGHER than white. If it is the other way round, set
 *      INVERT_READINGS = true in the main firmware.
 *   3. Hold the line under each sensor in turn (A0, A1, A2, A3, A4).
 *      Each one should change by 150 or more.
 */
const uint8_t PINS[5] = {A0, A1, A2, A3, A4};

void setup() {
  Serial.begin(115200);
}

void loop() {
  for (uint8_t i = 0; i < 5; i++) {
    analogRead(PINS[i]);                   // first read thrown away, same as the main firmware
    Serial.print(analogRead(PINS[i]));
    Serial.print(i < 4 ? '\t' : '\n');
  }
  uint32_t t = millis();
  while (millis() - t < 100) { }
}
