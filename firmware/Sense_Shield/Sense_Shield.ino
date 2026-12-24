/*
  ============================================================================
  Low-Cost Early Diabetic Peripheral Neuropathy (DPN) Screening Device
  Board: ESP32 DevKit V1
  (SD card logging removed - Serial + OLED only)
  ============================================================================

  WHAT THIS CODE DOES
  --------------------
  1. Reads 7 FSR (Force Sensitive Resistor) sensors placed at 7 standard
     pin-prick / sensation-test points on the leg (nail-on-string
     mechanism). Each reading tells us how much force was registered at
     that point during a prick cycle.
  2. Reads 2x DHT11 sensors (skin temperature + humidity) placed at two
     reference points (e.g. left foot / right foot). A temperature
     DIFFERENCE of more than ~2.2 C between two matched points on the
     feet is a clinically used early-warning sign of diabetic foot risk
     (inflammation / impending ulceration) - computed automatically.
  3. Reads 1x MPU6050 (accelerometer + gyroscope, standard GY-521 breakout
     with onboard red power LED) to get a simple gait / limb-stability
     proxy metric.
  4. Evaluates all of the above against configurable thresholds and
     raises a "RISK" flag per test point / modality.
  5. Drives a vibration motor (GPIO 2) as an immediate physical
     indication to the technician/patient whenever ANY unfavorable /
     out-of-range condition is detected.
  6. Prints every reading + risk flags as a CSV-style line to Serial, and
     shows a live summary on a 128x64 I2C OLED (SSD1306).

  This is a SCREENING aid, not a diagnostic device. All thresholds below
  are placeholders you MUST calibrate against your own sensor hardware
  and, ideally, against known-healthy vs. known-neuropathic test
  subjects/literature before drawing any conclusions.

  ----------------------------------------------------------------------
  PIN MAP (ESP32 DevKit V1)
  ----------------------------------------------------------------------
  FSR 1              GPIO 32   (ADC1_CH4)
  FSR 2              GPIO 33   (ADC1_CH5)
  FSR 3              GPIO 34   (ADC1_CH6, input-only)
  FSR 4              GPIO 35   (ADC1_CH7, input-only)
  FSR 5              GPIO 36 / VP (ADC1_CH0, input-only)
  FSR 6              GPIO 39 / VN (ADC1_CH3, input-only)
  FSR 7              GPIO 27   (ADC2_CH7 - ADC2 only works while Wi-Fi is
                                OFF; this sketch never starts Wi-Fi, so
                                it is fine. If you add Wi-Fi later, move
                                this FSR to an external ADC such as the
                                ADS1115.)
  DHT11 #1           GPIO 25
  DHT11 #2           GPIO 26
  MPU6050 (GY-521)   SDA -> GPIO 21, SCL -> GPIO 22   (I2C addr 0x68)
                      the module's onboard red LED is just its power
                      indicator - no extra GPIO/wiring needed for it.
  OLED SSD1306       SDA -> GPIO 21, SCL -> GPIO 22   (I2C addr 0x3C,
                      shares the same I2C bus as the MPU6050 - fine,
                      they sit at different addresses)
  Vibration motor    GPIO 2    (through a transistor/MOSFET driver -
                                 never drive a motor directly off a GPIO)

  NOTE: Servo, 2nd MPU6050, and SD card are NOT used in this build.
  DHT code is written to make it trivial to add a 3rd DHT sensor later -
  just add its pin to DHT_PINS[] and bump DHT_COUNT.

  ----------------------------------------------------------------------
  REQUIRED LIBRARIES (Arduino Library Manager)
  ----------------------------------------------------------------------
  - Adafruit MPU6050        (works with any standard GY-521 / MPU6050
                              breakout regardless of its onboard LED -
                              the LED is just power indication, it
                              doesn't change the I2C driver needed)
  - Adafruit Unified Sensor  (dependency of the above)
  - DHT sensor library (by Adafruit)
  - Adafruit SSD1306
  - Adafruit GFX Library
  - (Wire is bundled with the ESP32 core)
  ============================================================================
*/

#include <Wire.h>
#include <DHT.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------------------------------------------------------------
// PIN DEFINITIONS
// ---------------------------------------------------------------------
#define FSR1_PIN        32
#define FSR2_PIN        33
#define FSR3_PIN        34
#define FSR4_PIN        35
#define FSR5_PIN        36
#define FSR6_PIN        39
#define FSR7_PIN        27

#define FSR_COUNT       7
const int FSR_PINS[FSR_COUNT] = { FSR1_PIN, FSR2_PIN, FSR3_PIN, FSR4_PIN, FSR5_PIN, FSR6_PIN, FSR7_PIN };

// DHT sensors - written so a 3rd sensor can be added by just adding a pin here
#define DHT_TYPE        DHT11
#define DHT_COUNT       2
const int DHT_PINS[DHT_COUNT] = { 25, 26 };
DHT dhtSensors[DHT_COUNT] = { DHT(DHT_PINS[0], DHT_TYPE), DHT(DHT_PINS[1], DHT_TYPE) };

#define VIBRATION_PIN   2

#define MPU_I2C_ADDR    0x68
#define OLED_I2C_ADDR   0x3C
#define OLED_WIDTH      128
#define OLED_HEIGHT     64
#define OLED_RESET_PIN  -1   // shares ESP32 reset, no dedicated pin

// ---------------------------------------------------------------------
// THRESHOLDS -- CALIBRATE THESE FOR YOUR OWN HARDWARE / PROTOCOL
// ---------------------------------------------------------------------
// FSR raw ADC range on ESP32 is 0-4095 (12-bit ADC, 0-3.3V).
// A prick point is flagged as an abnormal sensory response only when
// its raw reading exceeds this value - i.e. force kept building past
// the threshold without the patient withdrawing / reacting. A low/idle
// reading is NOT flagged - that's just the normal resting state
// between prick cycles, not a risk condition.
#define FSR_MAX_THRESHOLD      50     // updated per request - above this = risk

// Clinically-referenced diabetic foot temperature asymmetry marker.
// A >2.2 C difference between two matched points is treated as a risk sign.
#define TEMP_ASYMMETRY_THRESHOLD_C   2.2

// Simple gait/limb-stability proxy from the single MPU6050.
// Resting gravity vector magnitude is ~9.8 m/s^2; large deviations or
// high angular rate suggest tremor / instability / poor proprioception.
#define ACCEL_DEVIATION_THRESHOLD    3.0   // m/s^2 deviation from 9.8
#define GYRO_INSTABILITY_THRESHOLD   60.0  // deg/s (any axis)

// How often we sample / display (milliseconds)
#define SAMPLE_INTERVAL_MS     1000

// How long the vibration motor buzzes once triggered (milliseconds)
#define VIBRATION_PULSE_MS     400

// ---------------------------------------------------------------------
// GLOBAL OBJECTS
// ---------------------------------------------------------------------
Adafruit_MPU6050 mpu;
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN);

unsigned long lastSampleTime = 0;
bool csvHeaderPrinted = false;

// ---------------------------------------------------------------------
// DATA STRUCTURE FOR ONE SAMPLE CYCLE
// ---------------------------------------------------------------------
struct SampleData {
  int      fsrRaw[FSR_COUNT];
  bool     fsrRisk[FSR_COUNT];

  float    dhtTemp[DHT_COUNT];
  float    dhtHum[DHT_COUNT];
  bool     dhtValid[DHT_COUNT];
  float    tempAsymmetry;
  bool     tempAsymmetryRisk;

  float    accelMagnitude;
  float    gyroMagnitude;
  bool     gaitRisk;

  bool     overallRisk;
};

SampleData sample;

// ---------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F("\n=== DPN Screening Device booting ==="));

  pinMode(VIBRATION_PIN, OUTPUT);
  digitalWrite(VIBRATION_PIN, LOW);

  // FSR pins are analog inputs, no pinMode needed, but set ADC attenuation
  // for the full 0-3.3V range on all FSR pins.
  for (int i = 0; i < FSR_COUNT; i++) {
    analogSetPinAttenuation(FSR_PINS[i], ADC_11db);
  }

  // --- DHT sensors ---
  for (int i = 0; i < DHT_COUNT; i++) {
    dhtSensors[i].begin();
  }

  // --- I2C bus (MPU6050 + OLED share it) ---
  Wire.begin(21, 22);

  // --- MPU6050 (GY-521 breakout) ---
  if (!mpu.begin(MPU_I2C_ADDR)) {
    Serial.println(F("[ERROR] MPU6050 not found! Check wiring/address."));
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println(F("[OK] MPU6050 initialized."));
  }

  // --- OLED ---
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
    Serial.println(F("[ERROR] SSD1306 OLED not found!"));
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("DPN Screening Device"));
    display.println(F("Initializing..."));
    display.display();
  }

  delay(500);
  Serial.println(F("=== Setup complete, starting sampling loop ===\n"));
}

// ---------------------------------------------------------------------
// LOOP
// ---------------------------------------------------------------------
void loop() {
  unsigned long now = millis();
  if (now - lastSampleTime < SAMPLE_INTERVAL_MS) {
    return;  // non-blocking pacing
  }
  lastSampleTime = now;

  readFSRs();
  readDHTs();
  readMPU();
  evaluateOverallRisk();

  updateOLED();
  driveVibrationMotor();

  printSerialCSV();
}

// ---------------------------------------------------------------------
// SENSOR READ FUNCTIONS
// ---------------------------------------------------------------------
void readFSRs() {
  for (int i = 0; i < FSR_COUNT; i++) {
    int raw = analogRead(FSR_PINS[i]);
    sample.fsrRaw[i] = raw;

    // Only flag risk when the raw reading exceeds FSR_MAX_THRESHOLD (50).
    // Idle/low readings are the normal resting state, not a risk.
    sample.fsrRisk[i] = (raw > FSR_MAX_THRESHOLD);
  }
}

void readDHTs() {
  for (int i = 0; i < DHT_COUNT; i++) {
    float t = dhtSensors[i].readTemperature();
    float h = dhtSensors[i].readHumidity();
    if (isnan(t) || isnan(h)) {
      sample.dhtValid[i] = false;
      sample.dhtTemp[i] = NAN;
      sample.dhtHum[i]  = NAN;
    } else {
      sample.dhtValid[i] = true;
      sample.dhtTemp[i] = t;
      sample.dhtHum[i]  = h;
    }
  }

  if (DHT_COUNT >= 2 && sample.dhtValid[0] && sample.dhtValid[1]) {
    sample.tempAsymmetry = fabs(sample.dhtTemp[0] - sample.dhtTemp[1]);
    sample.tempAsymmetryRisk = (sample.tempAsymmetry > TEMP_ASYMMETRY_THRESHOLD_C);
  } else {
    sample.tempAsymmetry = NAN;
    sample.tempAsymmetryRisk = false;
  }
}

void readMPU() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;
  float accelMag = sqrt(ax * ax + ay * ay + az * az);

  float gx = g.gyro.x * 57.2958;  // rad/s -> deg/s
  float gy = g.gyro.y * 57.2958;
  float gz = g.gyro.z * 57.2958;
  float gyroMag = sqrt(gx * gx + gy * gy + gz * gz);

  sample.accelMagnitude = accelMag;
  sample.gyroMagnitude = gyroMag;

  bool accelAbnormal = fabs(accelMag - 9.8) > ACCEL_DEVIATION_THRESHOLD;
  bool gyroAbnormal = gyroMag > GYRO_INSTABILITY_THRESHOLD;
  sample.gaitRisk = accelAbnormal || gyroAbnormal;
}

void evaluateOverallRisk() {
  bool anyFsrRisk = false;
  for (int i = 0; i < FSR_COUNT; i++) {
    if (sample.fsrRisk[i]) anyFsrRisk = true;
  }
  sample.overallRisk = anyFsrRisk || sample.tempAsymmetryRisk || sample.gaitRisk;
}

// ---------------------------------------------------------------------
// VIBRATION MOTOR - alerts on any unfavorable condition
// ---------------------------------------------------------------------
void driveVibrationMotor() {
  if (sample.overallRisk) {
    digitalWrite(VIBRATION_PIN, HIGH);
    delay(VIBRATION_PULSE_MS);   // short blocking pulse; fine at 1s sample interval
    digitalWrite(VIBRATION_PIN, LOW);
  } else {
    digitalWrite(VIBRATION_PIN, LOW);
  }
}

// ---------------------------------------------------------------------
// OLED DISPLAY
// ---------------------------------------------------------------------
void updateOLED() {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);

  display.println(F("DPN Screening"));
  display.print(F("FSR: "));
  for (int i = 0; i < FSR_COUNT; i++) {
    display.print(sample.fsrRisk[i] ? "R" : ".");
  }
  display.println();

  display.print(F("T1:"));
  display.print(sample.dhtValid[0] ? String(sample.dhtTemp[0], 1) : "NA");
  display.print(F(" T2:"));
  display.println(sample.dhtValid[1] ? String(sample.dhtTemp[1], 1) : "NA");

  display.print(F("dT:"));
  display.print(isnan(sample.tempAsymmetry) ? "NA" : String(sample.tempAsymmetry, 1));
  display.println(sample.tempAsymmetryRisk ? " !" : "");

  display.print(F("Gait: "));
  display.println(sample.gaitRisk ? "UNSTABLE" : "OK");

  display.setTextSize(2);
  display.setCursor(0, 48);
  display.println(sample.overallRisk ? F("RISK!") : F("Normal"));

  display.display();
}

// ---------------------------------------------------------------------
// SERIAL CSV OUTPUT (replaces SD logging - copy from the Serial Monitor
// or pipe COM port output to a .csv file on your PC if you want a log)
// ---------------------------------------------------------------------
void printSerialCSV() {
  if (!csvHeaderPrinted) {
    Serial.println(F(
      "millis,"
      "fsr1,fsr2,fsr3,fsr4,fsr5,fsr6,fsr7,"
      "fsr1_risk,fsr2_risk,fsr3_risk,fsr4_risk,fsr5_risk,fsr6_risk,fsr7_risk,"
      "dht1_temp,dht1_hum,dht2_temp,dht2_hum,temp_asymmetry,temp_risk,"
      "accel_mag,gyro_mag,gait_risk,overall_risk"
    ));
    csvHeaderPrinted = true;
  }

  Serial.print(millis());                                  Serial.print(',');
  for (int i = 0; i < FSR_COUNT; i++) { Serial.print(sample.fsrRaw[i]); Serial.print(','); }
  for (int i = 0; i < FSR_COUNT; i++) { Serial.print(sample.fsrRisk[i]); Serial.print(','); }

  Serial.print(sample.dhtValid[0] ? String(sample.dhtTemp[0], 1) : "NA"); Serial.print(',');
  Serial.print(sample.dhtValid[0] ? String(sample.dhtHum[0], 1)  : "NA"); Serial.print(',');
  Serial.print(sample.dhtValid[1] ? String(sample.dhtTemp[1], 1) : "NA"); Serial.print(',');
  Serial.print(sample.dhtValid[1] ? String(sample.dhtHum[1], 1)  : "NA"); Serial.print(',');
  Serial.print(isnan(sample.tempAsymmetry) ? "NA" : String(sample.tempAsymmetry, 1)); Serial.print(',');
  Serial.print(sample.tempAsymmetryRisk); Serial.print(',');

  Serial.print(sample.accelMagnitude, 2); Serial.print(',');
  Serial.print(sample.gyroMagnitude, 2);  Serial.print(',');
  Serial.print(sample.gaitRisk);          Serial.print(',');
  Serial.println(sample.overallRisk);
}