#include <LSM6DSV16XSensor.h> 
#include <SPI.h> 

#define SCK_PIN  6
#define MOSI_PIN 7
#define MISO_PIN 8
#define CS_PIN   10 

LSM6DSV16XSensor sensor(&SPI, CS_PIN, 10000000); // 10 MHz

// Structure: 2-byte sync + 4-byte timestamp + 24-byte data = 30 bytes
struct __attribute__((packed)) ImuPacket {
  uint16_t sync = 0xBBAA; 
  uint32_t timestamp;
  int32_t data[6];        
} packet;

int32_t filtered_accel[3] = {0, 0, 0};
int32_t filtered_gyro[3]  = {0, 0, 0};

const int FILTER_SHIFT = 3; // Increase to strengthen filter

int decimation_counter = 0;

void setup()
{
  Serial.begin(2000000); 
  
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, -1);
  
  sensor.begin(); 
  sensor.Enable_X(); 
  sensor.Enable_G();

  sensor.Set_X_ODR(7680.0f); // 7.68 Khz ODR
  sensor.Set_X_FS(4); // +-4g accel range
  sensor.Set_G_ODR(7680.0f);
  sensor.Set_G_FS(1000); // +- 1000 degs/s gyro range
}

void loop()
{
  uint8_t status = 0;
  sensor.Get_X_DRDY_Status(&status);
  
  if (status == 1) {
    int32_t raw_accel[3];
    int32_t raw_gyro[3];

    // Read the raw data
    sensor.Get_X_Axes(raw_accel);
    sensor.Get_G_Axes(raw_gyro);

    // Apply the high-speed integer EMA filter at the full 7.68 kHz
    for (int i = 0; i < 3; i++) {
      filtered_accel[i] += (raw_accel[i] - filtered_accel[i]) >> FILTER_SHIFT;
      filtered_gyro[i]  += (raw_gyro[i]  - filtered_gyro[i]) >> FILTER_SHIFT;
      
      packet.data[i]   = filtered_accel[i];
      packet.data[i+3] = filtered_gyro[i];
    }

    // Decimate the output to ~1 kHz (send every 7th sample) for USB bandwidth
    decimation_counter++;
    if (decimation_counter >= 7) {
      packet.timestamp = micros();
      Serial.write((uint8_t*)&packet, sizeof(packet));
      decimation_counter = 0;
    }
  }
}