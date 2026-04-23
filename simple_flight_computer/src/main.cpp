#include <settings.h>

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>

#include <state_machine.h>
#include <bmp_interface.h>
#include <server.h>

AsyncWebServer server(80);

void setup() {

  Serial.begin(9600);

  setupServos(SERVO_1_GPIO, SERVO_2_GPIO);

  // You can remove the password parameter if you want the AP to be open.
  // a valid password must have more than 7 characters
  if (!WiFi.softAP("Rss_flight_computer", "rocketry")) {
    Serial.print("Soft AP creation failed.");
    while (1);
  }

  IPAddress myIP = WiFi.softAPIP();

  Serial.print("AP IP address: ");
  Serial.println(myIP);

  setupWebServer(&server);

  server.begin();
  Serial.println("Server started");


  initializeBmp390();

  delay(300);

  // Use pressure at boot -> this means we will define altitude relative to the altitude on boot
  // is in Pa but required in hPa
  setReferencePressure(readPressure()/100);
}


unsigned long lastSensorTime = 0;
// Time delta compensating for lag, this aims to keep the distance between the measurements constant
unsigned long lastSensorTimeCompensated = 0; 

void loop() {

  unsigned long curTime = millis();

  unsigned long dt = curTime - lastSensorTime;
  unsigned long dt_compensated = curTime - lastSensorTimeCompensated;

  if(dt_compensated > BMP_POLL_RATE){

    // Serial.write("I'm alive");

    lastSensorTime = curTime;
    lastSensorTimeCompensated = curTime + (dt_compensated - BMP_POLL_RATE);
    performReadings(dt);

  }

  runStateMachine(curTime);
  
}


