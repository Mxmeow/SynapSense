
#include <Arduino.h>
#include <bluefruit.h>
#include <Wire.h>
#include <LSM6DS3.h>
#include <numeric>
#include <math.h>

#define WINDOW_SIZE 5
#define HISTORY_SIZE 250
#define RMS_THRESHOLD 0.5f
#define RMS_RESET_THRESHOLD 0.3f

// Gyroscope (wrist rotation) amplitude thresholds, deg/s RMS about the mean
#define GYRO_RMS_THRESHOLD 60.0f
#define GYRO_RMS_RESET_THRESHOLD 30.0f
#define GYRO_MIN_VARIANCE 1.0f             // (deg/s)^2, below this: no periodicity
#define ACCEL_MIN_VARIANCE 1e-4f           // g^2

// Periodicity (autocorrelation of smoothed accel)
#define SAMPLE_RATE_HZ 50
#define PERIOD_MIN_HZ 2.0f                 // slowest rhythm accepted
#define PERIOD_MAX_HZ 7.0f                 // fastest rhythm accepted
#define PERIOD_MIN_LAG ((int)(SAMPLE_RATE_HZ / PERIOD_MAX_HZ))
#define PERIOD_MAX_LAG ((int)(SAMPLE_RATE_HZ / PERIOD_MIN_HZ))
#define PERIOD_THRESHOLD 0.5f              // normalized autocorr peak (0..1)
#define PERIOD_EVAL_EVERY 25               // evaluate every 25 samples (0.5 s)

// Persistence: intense + rhythmic motion must last this many evaluations
#define PERSIST_EVALS 4                    // 4 x 0.5 s = 2 s (~6-10 jerks at 3-5 Hz)

// Local alert LED (XIAO onboard RGB LED is active-low)
#define ALERT_LED LED_RED
#define LED_BLINK_MS 150

// Device-fault LED (blue, active-low): slow blink while the IMU is down
#define FAULT_LED LED_BLUE
#define FAULT_BLINK_MS 500
#define IMU_RETRY_MS 2000

// Nordic UART Service
BLEUart bleuart;

// IMU
LSM6DS3 myIMU(I2C_MODE, 0x6A);

// Raw data
float ax, ay, az;
float gx, gy, gz;

// Smoothed data
float smooth_ax, smooth_ay, smooth_az;
float smooth_gx, smooth_gy, smooth_gz;

// Circular buffer
int buffer_index = 0;
int sample_count = 0;

float ax_buffer[WINDOW_SIZE], ay_buffer[WINDOW_SIZE], az_buffer[WINDOW_SIZE];
float gx_buffer[WINDOW_SIZE], gy_buffer[WINDOW_SIZE], gz_buffer[WINDOW_SIZE];

// Historical circular buffer
int history_index = 0;
int history_count = 0;

float ax_history[HISTORY_SIZE], ay_history[HISTORY_SIZE], az_history[HISTORY_SIZE];
float gx_history[HISTORY_SIZE], gy_history[HISTORY_SIZE], gz_history[HISTORY_SIZE];

// Smoothed accelerometer history (same indexing as the raw history)
float sax_history[HISTORY_SIZE], say_history[HISTORY_SIZE], saz_history[HISTORY_SIZE];

// Smoothed gyroscope history (same indexing)
float sgx_history[HISTORY_SIZE], sgy_history[HISTORY_SIZE], sgz_history[HISTORY_SIZE];

// Periodicity results
float periodicity = 0.0f;      // best normalized autocorrelation peak (either sensor)
float period_freq_hz = 0.0f;   // frequency of the strongest rhythm
bool periodic = false;         // either sensor is rhythmic
float accel_periodicity = 0.0f, gyro_periodicity = 0.0f;
float accel_freq_hz = 0.0f, gyro_freq_hz = 0.0f;
bool accel_periodic = false, gyro_periodic = false;
int period_counter = 0;

// Seizure-like movement detection
float acceleration_rms = 0.0f;
float gyro_rms = 0.0f;
float combined_score = 0.0f;         // accel/threshold + gyro/threshold (>=1 = intense)
float combined_periodicity = 0.0f;   // amplitude-weighted blend of both periodicities
float combined_freq_hz = 0.0f;
const char* event_source = "";   // which sensor(s) triggered: A, G or AG
bool alertSent = false;          // BLE notification delivered for this event
bool eventActive = false;        // suspected event declared (drives LED)
int persist_count = 0;           // consecutive qualifying evaluations

// Released by the Timer4 ISR every 20 ms; loop() sleeps until then
SemaphoreHandle_t sampleSem;

// IMU health (BLE runs even if the IMU fails, so the fault is reportable)
bool imuOk = false;
bool faultReported = false;
uint32_t lastImuRetry = 0;

// Function declarations
void SetupTimer();
void DataUpdate();
void ReadData();
void CheckForSeizures();
void UpdatePeriodicity();
float Autocorrelate(const float*, const float*, const float*, float, float&);
void UpdateAlertLed();
bool InitIMU();
void HandleImuFault();
bool SendSignal();

void connect_callback(uint16_t conn_handle){
  Serial.println("BLE connected!");
}

void disconnect_callback(uint16_t conn_handle,
uint8_t reason){
  Serial.println("BLE disconnected!");
}

void setup(){

  Serial.begin(115200);
  delay(1000);
  Serial.println("Starting XIAO BLE...");

  // Alert LED off (active-low)
  pinMode(ALERT_LED, OUTPUT);
  digitalWrite(ALERT_LED, HIGH);
  pinMode(FAULT_LED, OUTPUT);
  digitalWrite(FAULT_LED, HIGH);

  // Initialize Bluetooth
  Bluefruit.begin();

  // Set transmit power
  Bluefruit.setTxPower(4);

  // Device name
  Bluefruit.setName("XIAO-BLE");

  // Initialize Nordic UART Service
  bleuart.begin();

  // Connection callbacks
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  // Configure advertising
  Bluefruit.Advertising.addFlags(
    BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE
  );

  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);

  // Start advertising indefinitely
  Bluefruit.Advertising.start(0);
  Serial.println("Advertising started");

  sampleSem = xSemaphoreCreateBinary();

  // IMU is initialized AFTER BLE so a sensor fault can't stop advertising
  if (InitIMU()){
    SetupTimer();
  } else {
    Serial.println("IMU initialization failed! Will retry.");
  }
}

bool InitIMU(){
  myIMU.settings.accelSampleRate = 104;
  myIMU.settings.gyroSampleRate = 104;

  if (myIMU.begin() != 0){
    imuOk = false;
    return false;
  }

  imuOk = true;
  faultReported = false;
  digitalWrite(FAULT_LED, HIGH);
  Serial.println("IMU initialized!");
  return true;
}

// While the IMU is down: blink blue, report once over BLE, retry periodically
void HandleImuFault(){
  digitalWrite(FAULT_LED, ((millis() / FAULT_BLINK_MS) % 2 == 0) ? LOW : HIGH);

  if (!faultReported && Bluefruit.connected() && bleuart.notifyEnabled()){
    bleuart.println("Device fault: IMU not responding");
    faultReported = true;
  }

  if (millis() - lastImuRetry >= IMU_RETRY_MS){
    lastImuRetry = millis();
    if (InitIMU()){
      SetupTimer();
    }
  }
}

void loop(){

  // Sleep (CPU idles via FreeRTOS tickless idle) until the 50 Hz timer
  // fires. The timeout keeps the BLE/Serial handling below responsive.
  if (!imuOk){
    HandleImuFault();
    delay(20);
  } else if (xSemaphoreTake(sampleSem, pdMS_TO_TICKS(20)) == pdTRUE){
    DataUpdate();
    CheckForSeizures();
    ReadData();
  }

  UpdateAlertLed();

  // Receive data from phone
  while (bleuart.available()){
    int c = bleuart.read();
    Serial.write(c);

    if (c == 't'){
      // Test command: send an alert without shaking the board
      bleuart.println("TEST alert");
    } else {
      // Echo received data back to phone
      bleuart.write(c);
    }
  }

  // Send serial monitor input to phone
  while (Serial.available()){
    int c = Serial.read();
    bleuart.write(c);
  }

}

void SetupTimer(){

  // Stop timer and reset counter
  NRF_TIMER4->TASKS_STOP = 1;
  NRF_TIMER4->TASKS_CLEAR = 1;

  // Configure Timer4 for 32-bit timer mode
  NRF_TIMER4->MODE = 0b00000000;
  NRF_TIMER4->BITMODE = 0b00000011;

  // Set prescaler to 4 (16 MHz / 2^4 = 1 MHz)
  NRF_TIMER4->PRESCALER = 0b00000100;

  // 16,000,000 / (16 * 20000) = 50 Hz
  NRF_TIMER4->CC[0] = 20000;

  // Reset counter on compare match
  NRF_TIMER4->SHORTS = 0b00000001;

  // Clear pending compare flag
  NRF_TIMER4->EVENTS_COMPARE[0] = 0;

  // Enable compare match interrupt
  NRF_TIMER4->INTENSET = (1 << 16);

  // Configure and enable Timer4 interrupt
  NVIC_SetPriority(TIMER4_IRQn, 6);
  NVIC_ClearPendingIRQ(TIMER4_IRQn);
  NVIC_EnableIRQ(TIMER4_IRQn);

  // Start Timer4
  NRF_TIMER4->TASKS_START = 1;
}

void DataUpdate(){

  // Get Datapoints
  ax = myIMU.readFloatAccelX();
  ay = myIMU.readFloatAccelY();
  az = myIMU.readFloatAccelZ();

  gx = myIMU.readFloatGyroX();
  gy = myIMU.readFloatGyroY();
  gz = myIMU.readFloatGyroZ();

  // Store historical data
  ax_history[history_index] = ax;
  ay_history[history_index] = ay;
  az_history[history_index] = az;

  gx_history[history_index] = gx;
  gy_history[history_index] = gy;
  gz_history[history_index] = gz;

  history_index = (history_index + 1) % HISTORY_SIZE;

  if (history_count < HISTORY_SIZE){
    history_count++;
  }

  /*
  Queue of last couple points. It uses a buffer_index that
  averages the last WINDOW_SIZE amount of points.
  */

  ax_buffer[buffer_index] = ax;
  ay_buffer[buffer_index] = ay;
  az_buffer[buffer_index] = az;

  gx_buffer[buffer_index] = gx;
  gy_buffer[buffer_index] = gy;
  gz_buffer[buffer_index] = gz;

  buffer_index = (buffer_index + 1) % WINDOW_SIZE;

  if (sample_count < WINDOW_SIZE){
    sample_count++;
  }

  // Moving average filter
  auto average = [](float* buffer){
    return std::accumulate(
      buffer, buffer + sample_count, 0.0f
    ) / sample_count;
  };

  smooth_ax = average(ax_buffer);
  smooth_ay = average(ay_buffer);
  smooth_az = average(az_buffer);

  smooth_gx = average(gx_buffer);
  smooth_gy = average(gy_buffer);
  smooth_gz = average(gz_buffer);

  // Store smoothed history at the slot just written (history_index already advanced)
  int slot = (history_index + HISTORY_SIZE - 1) % HISTORY_SIZE;
  sax_history[slot] = smooth_ax;
  say_history[slot] = smooth_ay;
  saz_history[slot] = smooth_az;

  sgx_history[slot] = smooth_gx;
  sgy_history[slot] = smooth_gy;
  sgz_history[slot] = smooth_gz;
}

void ReadData(){

  // Accelerometer X
  Serial.print(">ax_raw,ax:");
  Serial.println(ax);
  Serial.print(">ax_smooth,ax:");
  Serial.println(smooth_ax);

  // Accelerometer Y
  Serial.print(">ay_raw,ay:");
  Serial.println(ay);
  Serial.print(">ay_smooth,ay:");
  Serial.println(smooth_ay);

  // Accelerometer Z
  Serial.print(">az_raw,az:");
  Serial.println(az);
  Serial.print(">az_smooth,az:");
  Serial.println(smooth_az);

  // Gyroscope X
  Serial.print(">gx_raw,gx:");
  Serial.println(gx);
  Serial.print(">gx_smooth,gx:");
  Serial.println(smooth_gx);

  // Gyroscope Y
  Serial.print(">gy_raw,gy:");
  Serial.println(gy);
  Serial.print(">gy_smooth,gy:");
  Serial.println(smooth_gy);

  // Gyroscope Z
  Serial.print(">gz_raw,gz:");
  Serial.println(gz);
  Serial.print(">gz_smooth,gz:");
  Serial.println(smooth_gz);

  // RMS acceleration
  Serial.print(">RMS,Detection:");
  Serial.println(acceleration_rms);

  Serial.print(">Threshold,Detection:");
  Serial.println(RMS_THRESHOLD);

  Serial.print(">Reset,Detection:");
  Serial.println(RMS_RESET_THRESHOLD);

  // Periodicity
  Serial.print(">Periodicity,Detection:");
  Serial.println(periodicity);

  Serial.print(">PeriodThreshold,Detection:");
  Serial.println(PERIOD_THRESHOLD);

  Serial.print(">PeriodFreqHz,Detection:");
  Serial.println(period_freq_hz);

  // Decision state (scaled so flags are visible next to the other traces)
  Serial.print(">Persist,State:");
  Serial.println(persist_count);

  Serial.print(">PersistNeeded,State:");
  Serial.println(PERSIST_EVALS);

  // Gyroscope (rotation)
  Serial.print(">GyroRMS,Gyro:");
  Serial.println(gyro_rms);

  Serial.print(">GyroThreshold,Gyro:");
  Serial.println(GYRO_RMS_THRESHOLD);

  Serial.print(">GyroReset,Gyro:");
  Serial.println(GYRO_RMS_RESET_THRESHOLD);

  Serial.print(">GyroPeriodicity,Periodicity:");
  Serial.println(gyro_periodicity);

  Serial.print(">AccelPeriodicity,Periodicity:");
  Serial.println(accel_periodicity);

  // Combined (shaking + rotation together)
  Serial.print(">CombinedScore,Combined:");
  Serial.println(combined_score);

  Serial.print(">CombinedNeeded,Combined:");
  Serial.println(1.0f);

  Serial.print(">CombinedPeriodicity,Periodicity:");
  Serial.println(combined_periodicity);

  Serial.print(">Periodic,State:");
  Serial.println(periodic ? 1 : 0);

  Serial.print(">EventActive,State:");
  Serial.println(eventActive ? 1 : 0);
}

void CheckForSeizures(){

  // Wait until historical buffer is filled
  if (history_count < HISTORY_SIZE){
    return;
  }

  // Calculate average acceleration on each axis
  auto average = [](float* buffer){
    return std::accumulate(
      buffer, buffer + HISTORY_SIZE, 0.0f
    ) / HISTORY_SIZE;
  };

  float mean_ax = average(ax_history);
  float mean_ay = average(ay_history);
  float mean_az = average(az_history);

  // Calculate squared acceleration deviations
  float sum = 0.0f;

  for (int i = 0; i < HISTORY_SIZE; i++){

    float x = ax_history[i] - mean_ax;
    float y = ay_history[i] - mean_ay;
    float z = az_history[i] - mean_az;

    sum += x*x + y*y + z*z;
  }

  // Root mean square of acceleration
  acceleration_rms = sqrtf(sum / HISTORY_SIZE);

  // Root mean square of rotation rate (mean removed), same method as accel
  float mean_gx = average(gx_history);
  float mean_gy = average(gy_history);
  float mean_gz = average(gz_history);

  float gsum = 0.0f;
  for (int i = 0; i < HISTORY_SIZE; i++){
    float x = gx_history[i] - mean_gx;
    float y = gy_history[i] - mean_gy;
    float z = gz_history[i] - mean_gz;
    gsum += x*x + y*y + z*z;
  }
  gyro_rms = sqrtf(gsum / HISTORY_SIZE);

  // Amplitude threshold per sensor
  bool accelHigh = acceleration_rms >= RMS_THRESHOLD;
  bool gyroHigh = gyro_rms >= GYRO_RMS_THRESHOLD;

  // Periodicity detection on smoothed data (re-evaluated every 0.5 s)
  if (++period_counter >= PERIOD_EVAL_EVERY){
    period_counter = 0;
    UpdatePeriodicity();

    // A sensor qualifies only if it is BOTH intense and rhythmic
    bool accelHit = accelHigh && accel_periodic;
    bool gyroHit = gyroHigh && gyro_periodic;

    // Combined: moderate shaking PLUS moderate rotation also counts even if
    // neither passes its own threshold. Amplitudes are normalized to their
    // thresholds and added; periodicity is blended, weighted by amplitude.
    float na = acceleration_rms / RMS_THRESHOLD;
    float ng = gyro_rms / GYRO_RMS_THRESHOLD;
    combined_score = na + ng;
    combined_periodicity = (combined_score > 0.0f)
      ? (na * accel_periodicity + ng * gyro_periodicity) / combined_score
      : 0.0f;
    combined_freq_hz = (na * accel_periodicity >= ng * gyro_periodicity)
      ? accel_freq_hz : gyro_freq_hz;
    bool combinedHit = combined_score >= 1.0f &&
                       combined_periodicity >= PERIOD_THRESHOLD;

    // Report the frequency of the qualifying sensor (stronger one if both)
    if (accelHit && (!gyroHit || accel_periodicity >= gyro_periodicity)){
      period_freq_hz = accel_freq_hz;
    } else if (gyroHit){
      period_freq_hz = gyro_freq_hz;
    } else if (combinedHit){
      period_freq_hz = combined_freq_hz;
    }

    // Persistence: intense AND rhythmic motion must be sustained
    if (accelHit || gyroHit || combinedHit){
      event_source = (accelHit && !gyroHit) ? "A" : (gyroHit && !accelHit) ? "G" : "AG";
      if (persist_count < PERSIST_EVALS) persist_count++;
    } else {
      persist_count = 0;
    }

    // Declare a suspected event (local alert works without BLE)
    if (persist_count >= PERSIST_EVALS && !eventActive){
      eventActive = true;
      Serial.println("Suspected event declared");
    }
  }

  // Deliver BLE notification once per event; retry until connected
  if (eventActive && !alertSent){
    alertSent = SendSignal();
  }

  // Reset (hysteresis) once movement subsides
  // (combined reset score uses the reset thresholds, mirroring the trigger)
  if (acceleration_rms / RMS_RESET_THRESHOLD +
      gyro_rms / GYRO_RMS_RESET_THRESHOLD < 1.0f){
    eventActive = false;
    alertSent = false;
    persist_count = 0;
  }
}

// Non-blocking LED: blink while an event is active, off otherwise
void UpdateAlertLed(){
  bool on = eventActive && ((millis() / LED_BLINK_MS) % 2 == 0);
  digitalWrite(ALERT_LED, on ? LOW : HIGH);
}

/*
Autocorrelation of a smoothed 3-axis history (mean removed, axes summed).
Returns the strongest normalized peak within PERIOD_MIN_LAG..PERIOD_MAX_LAG
(rhythm in the PERIOD_MIN_HZ..PERIOD_MAX_HZ band) and its frequency in
freqHz. 1.0 = perfectly periodic, ~0 = noise. Returns 0 if the signal
variance is below minVariance.
*/
float Autocorrelate(const float* hx, const float* hy, const float* hz,
                    float minVariance, float& freqHz){

  freqHz = 0.0f;

  // Copy history in chronological order (oldest first)
  static float x[3][HISTORY_SIZE];
  const float* src[3] = {hx, hy, hz};

  for (int a = 0; a < 3; a++){
    float mean = 0.0f;
    for (int i = 0; i < HISTORY_SIZE; i++){
      x[a][i] = src[a][(history_index + i) % HISTORY_SIZE];
      mean += x[a][i];
    }
    mean /= HISTORY_SIZE;
    for (int i = 0; i < HISTORY_SIZE; i++){
      x[a][i] -= mean;
    }
  }

  // Zero-lag energy (normalization)
  float r0 = 0.0f;
  for (int a = 0; a < 3; a++){
    for (int i = 0; i < HISTORY_SIZE; i++){
      r0 += x[a][i] * x[a][i];
    }
  }

  // Too little variance: nothing to correlate (avoids amplifying noise)
  if (r0 / HISTORY_SIZE < minVariance){
    return 0.0f;
  }

  float best = 0.0f;
  int bestLag = 0;

  for (int lag = PERIOD_MIN_LAG; lag <= PERIOD_MAX_LAG; lag++){
    float r = 0.0f;
    for (int a = 0; a < 3; a++){
      for (int i = 0; i + lag < HISTORY_SIZE; i++){
        r += x[a][i] * x[a][i + lag];
      }
    }
    // Compensate for fewer overlapping samples at larger lags
    float norm = (r / (HISTORY_SIZE - lag)) / (r0 / HISTORY_SIZE);
    if (norm > best){
      best = norm;
      bestLag = lag;
    }
  }

  freqHz = bestLag ? (float)SAMPLE_RATE_HZ / bestLag : 0.0f;
  return best;
}

// Periodicity of shaking (accel) and rotation (gyro), both on smoothed data
void UpdatePeriodicity(){

  accel_periodicity = Autocorrelate(sax_history, say_history, saz_history,
                                    ACCEL_MIN_VARIANCE, accel_freq_hz);
  gyro_periodicity = Autocorrelate(sgx_history, sgy_history, sgz_history,
                                   GYRO_MIN_VARIANCE, gyro_freq_hz);

  accel_periodic = accel_periodicity >= PERIOD_THRESHOLD;
  gyro_periodic = gyro_periodicity >= PERIOD_THRESHOLD;

  // Combined values for the existing plots
  periodic = accel_periodic || gyro_periodic;
  if (accel_periodicity >= gyro_periodicity){
    periodicity = accel_periodicity;
    period_freq_hz = accel_freq_hz;
  } else {
    periodicity = gyro_periodicity;
    period_freq_hz = gyro_freq_hz;
  }
}

bool SendSignal(){

  if (!Bluefruit.connected() || !bleuart.notifyEnabled()){
    return false;
  }

  // Short message so it fits the default 20-byte BLE payload
  char msg[20];
  snprintf(msg, sizeof(msg), "SEIZURE %.1fHz %s\n", period_freq_hz, event_source);

  if (bleuart.write((const uint8_t*)msg, strlen(msg)) > 0){
    Serial.println("Alert transmitted!");
    return true;
  }

  return false;
}

// Timer4 compare interrupt
extern "C" void TIMER4_IRQHandler(){

  if (NRF_TIMER4->EVENTS_COMPARE[0]){
    NRF_TIMER4->EVENTS_COMPARE[0] = 0;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(sampleSem, &woken);
    portYIELD_FROM_ISR(woken);
  }
}
