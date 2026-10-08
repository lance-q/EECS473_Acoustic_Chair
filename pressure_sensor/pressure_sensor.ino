const int sensorPin = A0;

const float VCC = 3.3;
const float R_FIXED = 22000.0;  // 22kΩ
const float ADC_MAX = 16383.0;  // 14-bit

void setup() {
  Serial.begin(115200);
  analogReadResolution(14);
}

void loop() {
  int adc = analogRead(sensorPin);  // 0~16383

  if (adc < 80) adc = 0;  // 14-bit 下的小噪声阈值

  float voltage = adc * VCC / ADC_MAX;

  float r_fsr = 99999999.0;
  float weight_g = 0.0;

  if (adc > 0 && voltage > 0.001) {
    r_fsr = R_FIXED * (VCC - voltage) / voltage;

    // 只是粗略估算，不是精确重量
    weight_g = 10000000.0 / r_fsr;
  }

  Serial.print("ADC:");
  Serial.print(adc);

  Serial.print("\tVoltage:");
  Serial.print(voltage, 3);
  Serial.print(3.3, 3);
  Serial.print(0, 3);

  Serial.print("\tR_FSR:");
  Serial.print(r_fsr);

  Serial.print("\tWeight_g:");
  Serial.println(weight_g);

  delay(50);
}