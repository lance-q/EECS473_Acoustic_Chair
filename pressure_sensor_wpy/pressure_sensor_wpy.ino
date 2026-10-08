const int sensorPin = A0;

void setup() {
  Serial.begin(115200);
  analogReadResolution(14);   // 0 ~ 16383
}

void loop() {
  int adc = analogRead(sensorPin);
  Serial.println(adc);
  delay(10);   // ~100 Hz
}