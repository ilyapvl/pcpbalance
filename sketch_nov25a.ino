#include <Wire.h>

#define ADXL1_ADDR 0x53
#define ADXL2_ADDR 0x1D
#define AS5600_ADDR 0x36

#define ADXL_REG_DEVID 0x00
#define ADXL_REG_POWER_CTL 0x2D
#define ADXL_REG_DATA_FORMAT 0x31
#define ADXL_REG_DATAX0 0x32
#define ADXL_REG_BW_RATE 0x2C

#define AS5600_REG_RAW_ANGLE_H 0x0C
#define AS5600_REG_RAW_ANGLE_L 0x0D
#define AS5600_REG_STATUS 0x0B

volatile int16_t ax1, ay1, az1;
volatile int16_t ax2, ay2, az2;
volatile uint16_t angle;
volatile uint32_t timestamp;

uint8_t i2c_buffer[8];

void setup() {
  Serial.begin(2000000);
  Wire.begin();
  Wire.setClock(400000);
  delay(100);
  
  i2cWrite(ADXL1_ADDR, ADXL_REG_POWER_CTL, 0x00);
  i2cWrite(ADXL1_ADDR, ADXL_REG_DATA_FORMAT, 0x08);
  i2cWrite(ADXL1_ADDR, ADXL_REG_BW_RATE, 0x0D);
  i2cWrite(ADXL1_ADDR, ADXL_REG_POWER_CTL, 0x08);
  
  i2cWrite(ADXL2_ADDR, ADXL_REG_POWER_CTL, 0x00);
  i2cWrite(ADXL2_ADDR, ADXL_REG_DATA_FORMAT, 0x08);
  i2cWrite(ADXL2_ADDR, ADXL_REG_BW_RATE, 0x0D);
  i2cWrite(ADXL2_ADDR, ADXL_REG_POWER_CTL, 0x08);
  
  uint8_t status = i2cRead(AS5600_ADDR, AS5600_REG_STATUS);
  if((status & 0x20) == 0) {
    Serial.println("#Magnet not detected!");
  }
  
  cli();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 15999;
  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11);
  TIMSK1 |= (1 << OCIE1A);
  sei();
  
  Serial.println("#Setup complete");
  Serial.println("#Timestamp(us),AX1,AY1,AZ1,AX2,AY2,AZ2,Angle");
}

void i2cWrite(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t i2cRead(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}

void i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, len);
  for(uint8_t i = 0; i < len; i++) {
    data[i] = Wire.read();
  }
}

void readAllSensors() {
  timestamp = micros();
  
  i2cReadBytes(ADXL1_ADDR, ADXL_REG_DATAX0, i2c_buffer, 6);
  ax1 = (i2c_buffer[1] << 8) | i2c_buffer[0];
  ay1 = (i2c_buffer[3] << 8) | i2c_buffer[2];
  az1 = (i2c_buffer[5] << 8) | i2c_buffer[4];
  
  i2cReadBytes(ADXL2_ADDR, ADXL_REG_DATAX0, i2c_buffer, 6);
  ax2 = (i2c_buffer[1] << 8) | i2c_buffer[0];
  ay2 = (i2c_buffer[3] << 8) | i2c_buffer[2];
  az2 = (i2c_buffer[5] << 8) | i2c_buffer[4];
  
  i2cReadBytes(AS5600_ADDR, AS5600_REG_RAW_ANGLE_H, i2c_buffer, 2);
  angle = (i2c_buffer[0] << 8) | i2c_buffer[1];
}

void fastPrintInt(int16_t val) {
  if(val < 0) {
    Serial.write('-');
    val = -val;
  }
  
  char buffer[7];
  uint8_t i = 0;
  
  do {
    buffer[i++] = (val % 10) + '0';
    val /= 10;
  } while(val > 0);
  
  while(i > 0) {
    Serial.write(buffer[--i]);
  }
}

void fastPrintUint(uint32_t val) {
  char buffer[11];
  uint8_t i = 0;
  
  do {
    buffer[i++] = (val % 10) + '0';
    val /= 10;
  } while(val > 0);
  
  while(i > 0) {
    Serial.write(buffer[--i]);
  }
}

void printAllData() {
  fastPrintUint(timestamp);
  Serial.write(',');
  
  fastPrintInt(ax1);
  Serial.write(',');
  fastPrintInt(ay1);
  Serial.write(',');
  fastPrintInt(az1);
  Serial.write(',');
  
  fastPrintInt(ax2);
  Serial.write(',');
  fastPrintInt(ay2);
  Serial.write(',');
  fastPrintInt(az2);
  Serial.write(',');
  
  fastPrintUint(angle);
  
  Serial.println();
}

void loop() {
  static uint32_t lastRead = 0;
  uint32_t now = micros();
  
  if(now - lastRead >= 1250) {
    readAllSensors();
    printAllData();
    lastRead = now;
  }
}

ISR(TIMER1_COMPA_vect) {
}
