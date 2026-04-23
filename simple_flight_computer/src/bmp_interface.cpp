#include <settings.h>

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP3XX.h>

Adafruit_BMP3XX bmp;
// TwoWire myWire = TwoWire();  // Create custom I2C instance

// TwoWire i2c();

float referencePressure = 0;

float altitudeBuffer[ALT_BUFFER_SIZE];
int altitudeBufferPos = -1;
bool altitudeReady = false;

float vertSpeedBuffer[VERT_SPEED_BUFFER_SIZE];
int vertSpeedBufferPos = 0;
int vertSpeedRecorded = 0;
bool vertSpeedReady = false;

void initializeBmp390(){

    while(!bmp.begin_I2C()){
        Serial.println("BMP initialization failure");
        delay(100);
    }

    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
    
    Serial.println("Initialized BMP successfully");
    
}

// Returns pressure in Pa from bmp (active reading)
float readPressure(){
    return bmp.readPressure();
}

float readTemperature(){
    return bmp.readTemperature();
}

float readAltitude(float seaLevel){
    return bmp.readAltitude(seaLevel);
}

void setReferencePressure(float pressure){
    referencePressure = pressure;
}

bool checkAltitudeReady(){
    return altitudeReady;
}

bool checkVertSpeedReady(){
    return vertSpeedReady;
}

std::optional<float> getAltitude(){

    if(!altitudeReady)
        return std::nullopt;

    return altitudeBuffer[altitudeBufferPos];
}

std::optional<float> getVerticalSpeed(){

    if(!vertSpeedReady)
        return std::nullopt;

    float speed = 0;
    for(int i = 0; i < VERT_SPEED_BUFFER_SIZE; i++)
        speed += vertSpeedBuffer[i];

    return speed/VERT_SPEED_BUFFER_SIZE;
}

void performReadings(float dt_millis)
{

  float altitude = readAltitude(referencePressure);

  int oldAltBufferPos = altitudeBufferPos;
  altitudeBufferPos = (altitudeBufferPos + 1) % ALT_BUFFER_SIZE;

  altitudeBuffer[altitudeBufferPos] = altitude;

  if (altitudeReady)
  {
    float vertSpeed = (altitudeBuffer[altitudeBufferPos] - altitudeBuffer[oldAltBufferPos]) / (dt_millis/1000);

    vertSpeedBufferPos = (vertSpeedBufferPos + 1) % VERT_SPEED_BUFFER_SIZE;
    vertSpeedBuffer[vertSpeedBufferPos] = vertSpeed;

    vertSpeedRecorded++;
    if(vertSpeedRecorded >= VERT_SPEED_BUFFER_SIZE)
        vertSpeedReady = true;
  }

  if (oldAltBufferPos > -1)
    altitudeReady = true;

}
