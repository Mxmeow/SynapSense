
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

// Seizure-like movement detection
float acceleration_rms = 0.0f;
bool alertSent = false;

// Timer interrupt flag
volatile bool MakeAReading = false;

// Function declarations
void SetupTimer();
void DataUpdate();
void ReadData();
void CheckForSeizures();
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

  // Initialize IMU
  myIMU.settings.accelSampleRate = 104;
  myIMU.settings.gyroSampleRate = 104;

  if (myIMU.begin() != 0){
    Serial.println("IMU initialization failed!");
    while (true){
      delay(1000);
    }
  }

  Serial.println("IMU initialized!");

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

  SetupTimer();
}

void loop(){

  // Check whether the timer requested a reading
  NVIC_DisableIRQ(TIMER4_IRQn);
  bool readingReady = MakeAReading;
  MakeAReading = false;
  NVIC_EnableIRQ(TIMER4_IRQn);

  if (readingReady){
    DataUpdate();
    CheckForSeizures();
    ReadData();
  }

  // Receive data from phone
  while (bleuart.available()){
    int c = bleuart.read();
    Serial.write(c);

    // Echo received data back to phone
    bleuart.write(c);
  }

  // Send serial monitor input to phone
  while (Serial.available()){
    int c = Serial.read();
    bleuart.write(c);
  }

  delay(1);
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

  // Amplitude threshold
  bool highAmplitude = acceleration_rms >= RMS_THRESHOLD;

  // Periodicity detection
  // To be implemented

  // Send notification if threshold is reached
  if (highAmplitude && !alertSent){
    alertSent = SendSignal();
  }

  // Reset once movement subsides
  if (acceleration_rms < RMS_RESET_THRESHOLD){
    alertSent = false;
  }
}

bool SendSignal(){

  if (Bluefruit.connected() && bleuart.notifyEnabled()){
    if (bleuart.println("High motion alert") > 0){
      Serial.println("Alert transmitted!");
      return true;
    }
  }

  return false;
}

// Timer4 compare interrupt
extern "C" void TIMER4_IRQHandler(){

  if (NRF_TIMER4->EVENTS_COMPARE[0]){
    NRF_TIMER4->EVENTS_COMPARE[0] = 0;
    MakeAReading = true;
  }
}
