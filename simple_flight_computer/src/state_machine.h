#pragma once
#include <optional>
#include <Arduino.h>
#include <settings.h>

enum STATES {

    // Flight computer in idle -> servos can be moved manually
    IDLE = 0,

    // Flight computer is waiting to be launched -> this happens if the vertical speed surpasses as pre set value
    ARMED = 1,

    ASCEND = 2,

    // Flight computer is passed apogee, it is now descending
    DESCEND = 3,
    
    // Flight computer has landed
    LANDED = 4

};

enum DEPLOYMENT_HEIGHT_MODE {

    // Deployment altitude is taken as absolute altitude
    ABSOLUTE = 0,

    // Deployment altitude is taken relative to altitude at launch of the rocket
    LAUNCH = 1,

    // Deployment altitude is taken relative to apogee (you want to use negative distances here)
    APOGEE = 2,

};

struct DeploymentSetting {
    
    int deployPosition;
    DEPLOYMENT_HEIGHT_MODE mode;
    float deployAltitude;

};

struct FlightReport {

    std::optional<float> launchAlt;

    std::optional<float> apogee;

    std::optional<unsigned long> apogeeTime;

    std::optional<float> servo1DeploymentAlt;

    std::optional<unsigned long> servo1DeploymentTime;

    std::optional<float> servo2DeploymentAlt;

    std::optional<unsigned long> servo2DeploymentTime;

    float maxAscendSpeed;

    float maxDescendSpeed;
};

String stateToString(STATES state);

String modeToString(DEPLOYMENT_HEIGHT_MODE mode);

std::optional<DEPLOYMENT_HEIGHT_MODE> stringToMode(String mode);

STATES getFlightState();

// Makes the flight computer be in idle again. This does not delete any data from the last flight
void reset();

// Arms the flight computer (returns if 0 if successful). This resets all flight data
int arm();

void runStateMachine(unsigned long time);

void setupServos(int servo1Pin, int servo2Pin);

// Returns 0 on success
int setServoManual(int servoNum, int position);

int setServoDeployment(int servoNum, int deployPosition, DEPLOYMENT_HEIGHT_MODE mode, float deploymentAltitude);

int setLaunchDetectVertSpeed(float vertSpeed);

std::optional<DeploymentSetting> getDeploymentSetting(int servoNum);

FlightReport getCurrentFlightReport();


float* getFlightAltitudeBuffer();

int getFlightAltitudeBufferStart();
int getFlightAltitudeBufferEnd();
int getLaunchDetectFlightBufferIndex();