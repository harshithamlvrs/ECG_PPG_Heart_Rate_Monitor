#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <LiquidCrystal.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// 1. SENSOR AND LCD CONFIGURATION
MAX30105 sensor;

// LCD: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(19, 23, 18, 17, 16, 15);

// ESP32 I2C pins
const int SDA_PIN = 21;
const int SCL_PIN = 22;

bool maxSensorOK = false;

// 2. AD8232 ECG CONFIGURATION
const int ECG_PIN = 34;
const int LO_PLUS_PIN = 27;
const int LO_MINUS_PIN = 26;

// ECG sampling: 250 Hz
const unsigned long ECG_SAMPLE_INTERVAL = 4000;

// Set true if ECG R-peaks point downward
const bool ECG_INVERT = false;

// ECG filter settings
const float BASELINE_ALPHA = 0.118f;
const float LOWPASS_ALPHA = 0.386f;

// Adaptive peak detection
const float MIN_PEAK_HEIGHT = 35.0f;
const float THRESHOLD_FRACTION = 0.30f;
const float PEAK_DECAY = 0.998f;

// Minimum drop required to confirm peak
const float PEAK_DROP_FRACTION = 0.25f;

// Minimum time between R-peaks: 350 ms
const unsigned long REFRACTORY_PERIOD = 350000;

// Acceptable ECG BPM range
const float ECG_MIN_BPM = 45.0f;
const float ECG_MAX_BPM = 180.0f;

// ECG timeout: 5 seconds
const unsigned long ECG_TIMEOUT = 5000000;

// ECG settling time after reconnecting electrodes
const unsigned long ECG_SETTLING_TIME = 2000000;

// 3. ECG VARIABLES
int ecgValue = 0;

bool leadOff = false;
bool ecgInitialized = false;

float baseline = 0.0f;
float lowpass = 0.0f;
float filteredECG = 0.0f;

float signalPeak = 0.0f;
float adaptiveThreshold = MIN_PEAK_HEIGHT;

bool trackingPeak = false;
bool peakArmed = true;

float peakValue = 0.0f;

unsigned long peakTime = 0;
unsigned long lastRPeakTime = 0;
unsigned long lastValidECGTime = 0;
unsigned long ecgStartTime = 0;

float currentECGBPM = 0.0f;
float averageECGBPM = 0.0f;

// RR interval moving average
const byte ECG_RATE_SIZE = 5;
float rrValues[ECG_RATE_SIZE] = {0};
byte ecgRateSpot = 0;
byte validECGBeats = 0;

// 4. PPG HEART RATE SETTINGS
const byte RATE_SIZE = 5;
byte rates[RATE_SIZE] = {0};
byte rateSpot = 0;
byte validBeats = 0;

unsigned long lastBeat = 0;
unsigned long lastValidPPGTime = 0;

float currentBPM = 0;
int averageBPM = 0;

const float MIN_BPM = 45.0f;
const float MAX_BPM = 180.0f;

// Finger detection threshold
const long FINGER_THRESHOLD = 50000;

// PPG timeout: 5 seconds
const unsigned long TIMEOUT = 5000;
bool fingerPresent = false;
long latestIR = 0;

// 5. PPG FOOT DETECTION

long previousIR = 0;
long currentIR = 0;

float ppgDerivative = 0;

bool firstPPGSample = true;

unsigned long previousSampleTime = 0;

bool wasFalling = false;
bool previousFootDetected = false;

unsigned long lastFootTime = 0;

const unsigned long MIN_FOOT_INTERVAL = 300000;

// Enable only when testing PPG foot detection
const bool PRINT_PPG_FOOT = false;

// 6. DISPLAY AND SERIAL TIMING
unsigned long lastPrint = 0;
unsigned long lastSerialPrint = 0;

const unsigned long LCD_INTERVAL = 1000;
const unsigned long SERIAL_INTERVAL = 20;

// Sensor agreement threshold
const float HR_DIFFERENCE_THRESHOLD = 10.0f;

// 7. SHARED ECG DATA
// Protect data shared between the ECG task
// and the main Arduino loop.

portMUX_TYPE ecgMux = portMUX_INITIALIZER_UNLOCKED;

struct ECGData {
  int raw;
  float filtered;
  float threshold;
  float bpm;
  bool leadsDisconnected;
};

ECGData sharedECG = {0, 0, 35, 0, true};

void publishECGData() {

  portENTER_CRITICAL(&ecgMux);

  sharedECG.raw = ecgValue;
  sharedECG.filtered = filteredECG;
  sharedECG.threshold = adaptiveThreshold;
  sharedECG.bpm = averageECGBPM;
  sharedECG.leadsDisconnected = leadOff;

  portEXIT_CRITICAL(&ecgMux);
}

ECGData getECGData() {
  ECGData data;
  portENTER_CRITICAL(&ecgMux);
  data = sharedECG;
  portEXIT_CRITICAL(&ecgMux);
  return data;
}

// 8. RESET PPG HEART RATE
void resetHeartRate() {
  lastBeat = 0;
  lastValidPPGTime = 0;

  currentBPM = 0;
  averageBPM = 0;

  rateSpot = 0;
  validBeats = 0;

  for (byte i = 0; i < RATE_SIZE; i++) {
    rates[i] = 0;
  }

  firstPPGSample = true;
  wasFalling = false;
  previousFootDetected = false;
  lastFootTime = 0;
}

// 9. RESET ECG HEART RATE
void resetECGBPM() {
  currentECGBPM = 0;
  averageECGBPM = 0;

  lastRPeakTime = 0;
  lastValidECGTime = 0;

  ecgRateSpot = 0;
  validECGBeats = 0;

  trackingPeak = false;
  peakArmed = true;

  peakValue = 0;
  peakTime = 0;

  for (byte i = 0; i < ECG_RATE_SIZE; i++) {
    rrValues[i] = 0;
  }
}

// 10. RESET ECG FILTER
void resetECGFilter() {
  resetECGBPM();

  ecgInitialized = false;

  baseline = 0;
  lowpass = 0;
  filteredECG = 0;

  signalPeak = 0;
  adaptiveThreshold = MIN_PEAK_HEIGHT;
}

// 11. LCD DISPLAY FUNCTION
void displayLCD(const char* line1, const char* line2) {
  lcd.setCursor(0, 0);
  lcd.print("                ");

  lcd.setCursor(0, 1);
  lcd.print("                ");

  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print(line2);
}

// 12. RECORD ECG R-PEAK
void recordRPeak(unsigned long detectedTime) {
  // First peak establishes reference time
  if (lastRPeakTime == 0) {
    lastRPeakTime = detectedTime;
    return;
  }

  // Calculate RR interval in microseconds
  unsigned long RRInterval = detectedTime - lastRPeakTime;
  if (RRInterval == 0) {
    return;
  }

  float newBPM = 60000000.0f / RRInterval;

  // Reject peaks that occur too soon
  if (newBPM > ECG_MAX_BPM) {
    return;
  }

  // Re-synchronize after a long interval
  if (newBPM < ECG_MIN_BPM) {
    resetECGBPM();
    lastRPeakTime = detectedTime;
    return;
  }

  // Valid RR interval
  lastRPeakTime = detectedTime;
  lastValidECGTime = detectedTime;

  currentECGBPM = newBPM;

  // Store RR interval rather than BPM
  rrValues[ecgRateSpot] = RRInterval;

  ecgRateSpot =(ecgRateSpot + 1) % ECG_RATE_SIZE;

  if (validECGBeats < ECG_RATE_SIZE) {
    validECGBeats++;
  }

  // Wait for at least three valid intervals
  if (validECGBeats < 3) {
    averageECGBPM = 0;
    return;
  }

  // Calculate average RR interval
  float totalRR = 0;

  for (byte i = 0; i < validECGBeats; i++) {
    totalRR += rrValues[i];
  }

  float averageRR = totalRR / validECGBeats;

  // Convert average RR interval to BPM
  averageECGBPM = 60000000.0f / averageRR;
}

// 13. ECG SIGNAL PROCESSING
void readECG() {
  unsigned long currentMicros = micros();

  // Check electrode connections
  leadOff =(digitalRead(LO_PLUS_PIN) == HIGH) || (digitalRead(LO_MINUS_PIN) == HIGH);

  if (leadOff) {
    resetECGFilter();
    ecgValue = 0;
    publishECGData();
    return;
  }

  // Read raw ECG signal
  ecgValue = analogRead(ECG_PIN);

  // Initialize filter
  if (!ecgInitialized) {
    baseline = ecgValue;
    lowpass = 0;
    ecgStartTime = currentMicros;
    ecgInitialized = true;
    publishECGData();
    return;
  }

  // HIGH-PASS FILTER: BASELINE REMOVAL
  baseline += BASELINE_ALPHA *(ecgValue - baseline);
  float highpass = ecgValue - baseline;

  // LOW-PASS FILTER: NOISE REDUCTION
  lowpass += LOWPASS_ALPHA * (highpass - lowpass);
  filteredECG = lowpass;

  // ECG POLARITY
  float detectionSignal;

  if (ECG_INVERT) {
    detectionSignal = -filteredECG;

  } else {
    detectionSignal = filteredECG;
  }

  // ALLOW FILTER TO STABILIZE
  if (currentMicros - ecgStartTime < ECG_SETTLING_TIME) {
    publishECGData();
    return;
  }

  // ADAPTIVE THRESHOLD
  signalPeak *= PEAK_DECAY;

  if (detectionSignal > signalPeak) {
    signalPeak = detectionSignal;
  }

  adaptiveThreshold = fmaxf(
      MIN_PEAK_HEIGHT,
      THRESHOLD_FRACTION * signalPeak
  );

  // RE-ARM PEAK DETECTOR
  if (!trackingPeak && detectionSignal < adaptiveThreshold * 0.5f) {
    peakArmed = true;
  }

  // R-PEAK DETECTION
  if (!trackingPeak) {

    bool refractoryComplete = lastRPeakTime == 0 || currentMicros - lastRPeakTime >= REFRACTORY_PERIOD;

    if (peakArmed && refractoryComplete && detectionSignal > adaptiveThreshold) {
      trackingPeak = true;
      peakValue = detectionSignal;
      peakTime = currentMicros;
    }

  } else {

    // Track highest point of the peak
    if (detectionSignal > peakValue) {
      peakValue = detectionSignal;
      peakTime = currentMicros;
    }

    // Required drop after the peak
    float requiredDrop = fmaxf(
        10.0f,
        PEAK_DROP_FRACTION * peakValue
    );

    // Confirm peak when signal falls
    if (detectionSignal < peakValue - requiredDrop) {
      recordRPeak(peakTime);
      trackingPeak = false;
      peakArmed = false;
    }
  }

  // ECG HEARTBEAT TIMEOUT
  if (lastValidECGTime != 0 &&
      currentMicros - lastValidECGTime >
      ECG_TIMEOUT) {

    resetECGBPM();
  }

  publishECGData();
}

// 14. Task 1: INDEPENDENT ECG SAMPLING TASK
void ecgTask(void* parameter) {
  unsigned long nextSample = micros();

  for (;;) {
    unsigned long now = micros();

    //checks whether 4000 us have elapsed and calls readECG
    if ((int32_t)(now - nextSample) >= 0) {
      readECG();
      nextSample += ECG_SAMPLE_INTERVAL;

      // Resynchronize if sampling falls behind
      if ((int32_t)(micros() - nextSample) >= 0) {
        nextSample = micros() + ECG_SAMPLE_INTERVAL;
      }
    }

    // Allow other ESP32 FreeRTOS tasks to run
    vTaskDelay(1);
  }
}

// 15. PPG FOOT DETECTION
bool detectPPGFoot( long irValue, unsigned long sampleTime, unsigned long &footTime) {
  bool detectedFoot = false;

  if (firstPPGSample) {
    previousIR = irValue;
    previousSampleTime = sampleTime;
    firstPPGSample = false;
    return false;
  }

  currentIR = irValue;
  unsigned long oldSampleTime = previousSampleTime;
  unsigned long deltaTime = sampleTime - previousSampleTime;

  if (deltaTime == 0) {
    return false;
  }

  ppgDerivative = (float)(currentIR - previousIR)/(float)deltaTime;
  previousIR = currentIR;
  previousSampleTime = sampleTime;

  if (ppgDerivative < 0) {
    wasFalling = true;

  } 
  else if (ppgDerivative > 0 && wasFalling) {
    unsigned long candidateFootTime = oldSampleTime;

    if (!previousFootDetected || candidateFootTime - lastFootTime > MIN_FOOT_INTERVAL) {
      footTime = candidateFootTime;
      lastFootTime = candidateFootTime;

      previousFootDetected = true;
      detectedFoot = true;
    }
    wasFalling = false;
  }
  return detectedFoot;
}

// 16. MAX30102 PPG PROCESSING
void readPPG() {
  if (!maxSensorOK) {
    return;
  }

  sensor.check();

  while (sensor.available()) {
    long irValue = sensor.getFIFOIR();
    sensor.nextSample();

    latestIR = irValue;

    unsigned long sampleTime = micros();

    unsigned long footTime = 0;

    // FINGER DETECTION
    if (irValue < FINGER_THRESHOLD) {
      if (fingerPresent) {
        fingerPresent = false;
        resetHeartRate();
      }
      continue;
    }

    if (!fingerPresent) {
      fingerPresent = true;
      resetHeartRate();
    }

    // PPG HEARTBEAT DETECTION
    if (checkForBeat(irValue)) {
      unsigned long beatTime = millis();

      if (lastBeat != 0) {
        unsigned long delta = beatTime - lastBeat;

        if (delta > 0) {
          currentBPM = 60000.0f / delta;

          if (currentBPM >= MIN_BPM && currentBPM <= MAX_BPM) {
            lastValidPPGTime = beatTime;
            rates[rateSpot] = (byte)currentBPM;
            rateSpot =(rateSpot + 1) % RATE_SIZE;
            if (validBeats < RATE_SIZE) {
              validBeats++;
            }

            int total = 0;
            for (byte i = 0; i < validBeats; i++) {
              total += rates[i];
            }

            averageBPM = total / validBeats;
          }
        }
      }
      lastBeat = beatTime;
    }

    // PPG FOOT DETECTION
    if (detectPPGFoot(irValue, sampleTime, footTime)) {

      if (PRINT_PPG_FOOT) {
        Serial.print("PPG Foot: ");
        Serial.println(footTime);
      }
    }
  }

  // PPG HEARTBEAT TIMEOUT
  if (lastValidPPGTime != 0 && millis() - lastValidPPGTime > TIMEOUT) {
    resetHeartRate();
  }
}

// 17. HEART RATE CLASSIFICATION
const char* classifyHeartRate(float bpm) {
  if (bpm <= 0) {
    return "NO READING";
  } 
  else if (bpm < 60) {
    return "LOW";
  } 
  else if (bpm <= 100) {
    return "NORMAL";
  } 
  else {
    return "HIGH";
  }
}

// 18. SERIAL MONITOR OUTPUT
void updateSerial() {
  if (millis() - lastSerialPrint < SERIAL_INTERVAL) {
    return;
  }

  lastSerialPrint = millis();
  ECGData ecg = getECGData();
  float difference = 0;

  bool bothValid = ecg.bpm > 0 && averageBPM > 0 && !ecg.leadsDisconnected && fingerPresent;

  if (bothValid) {
    difference = fabsf(ecg.bpm - averageBPM);
  }

  Serial.print("ECG_RAW:");
  Serial.print(ecg.raw);

  Serial.print("\tECG_FILTERED:");
  Serial.print(ecg.filtered, 1);

  Serial.print("\tTHRESHOLD:");
  Serial.print(ecg.threshold, 1);

  Serial.print("\tECG_BPM:");
  Serial.print(ecg.bpm, 1);

  Serial.print("\tPPG_BPM:");
  Serial.print(averageBPM);

  Serial.print("\tIR:");
  Serial.print(latestIR);

  Serial.print("\tDIFFERENCE:");
  Serial.print(difference, 1);

  Serial.print("\tMISMATCH:");

  if (bothValid && difference > HR_DIFFERENCE_THRESHOLD) {
    Serial.print(1);
  } 
  else {
    Serial.print(0);
  }

  Serial.print("\tBOTH_VALID:");
  Serial.println(bothValid ? 1 : 0);
}

// 19. LCD UPDATE
void updateLCD() {
  ECGData ecg = getECGData();

  char line1[17];
  char line2[17];

  // ECG DISPLAY
  if (ecg.leadsDisconnected) {
    snprintf(line1, sizeof(line1), "ECG: LEADS OFF");
  } 
  else if (ecg.bpm <= 0) {
    snprintf(line1, sizeof(line1), "ECG: Measuring");
  } 
  else {
    snprintf(line1, sizeof(line1), "ECG: %3.0f BPM", ecg.bpm);
  }

  // PPG DISPLAY
  if (!maxSensorOK) {
    snprintf(line2, sizeof(line2), "PPG: ERROR");
  } 
  else if (!fingerPresent) {
    snprintf(line2, sizeof(line2), "PPG: No Finger");
  } 
  else if (averageBPM <= 0) {
    snprintf(line2, sizeof(line2), "PPG: Measuring");
  } 
  else {
    snprintf(line2, sizeof(line2), "PPG: %3d BPM",averageBPM);
  }
  displayLCD(line1, line2);
}

// 20. SETUP
void setup() {
  Serial.begin(115200);

  // LCD INITIALIZATION
  lcd.begin(16, 2);

  displayLCD("Heart Monitor", "Initializing...");

  // AD8232 INITIALIZATION
  pinMode(ECG_PIN, INPUT);

  pinMode(LO_PLUS_PIN, INPUT);
  pinMode(LO_MINUS_PIN, INPUT);

  analogReadResolution(12);

  analogSetPinAttenuation(ECG_PIN, ADC_11db);

  resetECGFilter();

  // MAX30102 INITIALIZATION
  Wire.begin(SDA_PIN, SCL_PIN);

  if (sensor.begin(Wire,I2C_SPEED_STANDARD)) {
    sensor.setup();
    sensor.setPulseAmplitudeRed(0);
    maxSensorOK = true;

    Serial.println("MAX30102 initialized!");

  } 
  else {
    maxSensorOK = false;
    Serial.println("MAX30102 NOT detected!");
  }

  // START INDEPENDENT ECG TASK
  BaseType_t taskResult =
    xTaskCreatePinnedToCore(
      ecgTask,
      "ECG Sampling",
      4096, //2^12 bytes
      NULL,
      2,  //scheduling priority
      NULL,
      0 //pin task to Core 0
    );

  if (taskResult != pdPASS) {
    Serial.println("ECG task creation failed!");

    displayLCD("ECG Task Error", "Restart ESP32");

    while (1) {
      delay(1000);
    }
  }
  Serial.println("ECG sampling started!");

  displayLCD("Sensors Ready", "Place Finger");
  delay(1000);
}

// 21. Task 2: MAIN LOOP
void loop() {
  // Process MAX30102 readings
  readPPG();

  // Print sensor readings
  updateSerial();

  // Update LCD once every second
  if (millis() - lastPrint >= LCD_INTERVAL) {
    lastPrint = millis();
    updateLCD();
  }

//delay to allow scheduling
  delay(1);
}
