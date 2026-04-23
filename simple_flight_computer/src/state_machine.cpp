#include <settings.h>
#include <Servo.h>
#include <state_machine.h>
#include <bmp_interface.h>

Servo servo1;
Servo servo2;

STATES state = STATES::IDLE;

String stateNameLookup[] = {
    "IDLE",
    "ARMED",
    "ASCEND",
    "DESCEND",
    "LANDED",
};

String modeNameLookup[] = {
    "ABSOLUTE",
    "LAUNCH",
    "APOGEE",
};

std::optional<DeploymentSetting> servo1DeploymentSetting = std::nullopt;
std::optional<DeploymentSetting> servo2DeploymentSetting = std::nullopt;

FlightReport flightState;


float flightAltitudeBuffer[FLIGHT_RECORD_BUFFER_SIZE];
// float flightVertSpeedBuffer[FLIGHT_RECORD_BUFFER_SIZE];

int flightAltitudeBufferStart = 0;
int flightAltitudeBufferEnd = 0;
int launchDetectFlightBufferIndex = 0;

float* getFlightAltitudeBuffer(){
    return flightAltitudeBuffer;
}

int getFlightAltitudeBufferStart(){
    return flightAltitudeBufferStart;
}
int getFlightAltitudeBufferEnd(){
    return flightAltitudeBufferEnd;
}
int getLaunchDetectFlightBufferIndex(){
    return launchDetectFlightBufferIndex;
}

long iteration = -1;

unsigned long launchTime = 0;

float launchDetectVertSpeed = DEFAULT_LAUNCH_DETECT_VERT_SPEED;

bool firstRun = true;
unsigned long lastTime;
int launchDetectCount = 0;
int descendCount = 0;
int landingDetectCount = 0;
int servo1DeployCount = 0;
int servo2DeployCount = 0;
bool servo1Deployed = false;
bool servo2Deployed = false;


void setupServos(int servo1Pin, int servo2Pin) {

    servo1.attach(servo1Pin);
    servo2.attach(servo2Pin);

}

int setServoManual(int servoNum, int position){

    if(state != STATES::IDLE)
        return 1;

    if(servoNum == 1){
        Serial.printf("Setting servo 1 to %i\n", position);
        servo1.write(position);
        return 0;
    }

    if(servoNum == 2){
        Serial.printf("Setting servo 2 to %i\n", position);
        servo2.write(position);
        return 0;
    }

    return 4;
    
}

String stateToString(STATES state){
    return stateNameLookup[state];
}

String modeToString(DEPLOYMENT_HEIGHT_MODE mode){
    return modeNameLookup[mode];
}

std::optional<DEPLOYMENT_HEIGHT_MODE> stringToMode(String mode){

    String copy = String(mode);
    copy.toUpperCase();
    
    if(copy == "ABSOLUTE")
        return DEPLOYMENT_HEIGHT_MODE::ABSOLUTE;

    if(copy == "LAUNCH")
        return DEPLOYMENT_HEIGHT_MODE::LAUNCH;
    
    if(copy == "APOGEE")
        return DEPLOYMENT_HEIGHT_MODE::APOGEE;

    return std::nullopt;

}


STATES getFlightState(){
    return state;
}

void reset(){
    state = STATES::IDLE;
}

// Arms the flight computer (returns if 0 if successful). This resets all flight data
int arm(){

    if(state != STATES::IDLE)
        return 1;

    if(!checkAltitudeReady())
        return 2;

    if(!checkVertSpeedReady())
        return 3;

    #ifdef REQUIRE_DEPLOYMENT_SETTING_FOR_ARM
    // One servo needs configured deployment settings
    if(!servo1DeploymentSetting.has_value() && !servo2DeploymentSetting.has_value())
        return 3;
    #endif

    flightState = {};

    state = STATES::ARMED;
    launchDetectCount = 0;

    flightAltitudeBufferStart = 0;
    flightAltitudeBufferEnd = 0;
    launchDetectFlightBufferIndex = 0; 

    return 0;
}

int setServoDeployment(int servoNum, int deployPosition, DEPLOYMENT_HEIGHT_MODE mode, float deploymentAltitude){

    if(state != STATES::IDLE)
        return 1;

    DeploymentSetting settings = {
        .deployPosition = deployPosition,
        .mode = mode,
        .deployAltitude = deploymentAltitude,
    };

    if(servoNum == 1){
        servo1DeploymentSetting = std::optional<DeploymentSetting>(settings);
        return 0;
    }

    if(servoNum == 2){
        servo2DeploymentSetting = std::optional<DeploymentSetting>(settings);
        return 0;
    }

    return 4;
}

int setLaunchDetectVertSpeed(float vertSpeed){

    if(state != STATES::IDLE)
        return 1;

    launchDetectVertSpeed = vertSpeed;

    return 0;
}

std::optional<DeploymentSetting> getDeploymentSetting(int servoNum){

    if(servoNum == 1)
        return servo1DeploymentSetting;
    
    if(servoNum == 2)
        return servo2DeploymentSetting;

    return std::nullopt;
}

FlightReport getCurrentFlightReport(){
    return flightState;
}


void runArmed(unsigned long t, unsigned long dt_millis, std::optional<float> alt, std::optional<float> vertSpeed){

    if(!vertSpeed.has_value())
        return;

    if(vertSpeed.value() > launchDetectVertSpeed){
        launchDetectCount++;
        launchDetectFlightBufferIndex = flightAltitudeBufferEnd; 
    }
    else{
        launchDetectCount = 0;
    }

    if(launchDetectCount < LAUNCH_DETECT_COUNT)
        return;

    launchTime = t;
    flightState.launchAlt = alt;
    descendCount = 0;
    flightState.maxAscendSpeed = 0;
    state = STATES::ASCEND;

}


void runAscend(unsigned long t, unsigned long dt_millis,  std::optional<float> alt, std::optional<float> vertSpeed){


    if(!vertSpeed.has_value()){
        descendCount = 0;
        return;
    }

    if(vertSpeed.value() > flightState.maxAscendSpeed)
        flightState.maxAscendSpeed = vertSpeed.value();

    if(vertSpeed.value() < 0){

        if(descendCount <= 0){
            flightState.apogee = alt.value();
            flightState.apogeeTime = t - launchTime;
        }

        descendCount++;
    }
    else{
        descendCount = 0;
    }

    if(descendCount >= APOGEE_DETECT_COUNT){
        landingDetectCount = 0;
        servo1DeployCount = 0;
        servo2DeployCount = 0;
        servo1Deployed = false;
        servo2Deployed = false;
        state = STATES::DESCEND;
    }

}


void runDescend(unsigned long t,  unsigned long dt_millis,  std::optional<float> alt, std::optional<float> vertSpeed){
    

    if(!vertSpeed.has_value()){
        landingDetectCount = 0;
        return;
    }

    float a = alt.value();

    float launchDist = a - flightState.launchAlt.value();
    float apogeeDist = a - flightState.apogee.value();

    if(!servo1Deployed && servo1DeploymentSetting.has_value()){

        auto s = servo1DeploymentSetting.value();
        bool deployed = false;

        if(s.mode == DEPLOYMENT_HEIGHT_MODE::ABSOLUTE && a < s.deployAltitude){
            deployed = true;
        }

        if(s.mode == DEPLOYMENT_HEIGHT_MODE::LAUNCH && launchDist < s.deployAltitude){
            deployed = true;
        }

        if(s.mode == DEPLOYMENT_HEIGHT_MODE::APOGEE && apogeeDist < s.deployAltitude){
            deployed = true;
        }

        if(deployed){
            servo1DeployCount++;
        }
        else{
            servo1DeployCount = 0;
        }

    }

    if(!servo2Deployed && servo2DeploymentSetting.has_value()){

        auto s = servo2DeploymentSetting.value();
        bool deployed = false;

        if(s.mode == DEPLOYMENT_HEIGHT_MODE::ABSOLUTE && a < s.deployAltitude){
            deployed = true;
        }

        if(s.mode == DEPLOYMENT_HEIGHT_MODE::LAUNCH && launchDist < s.deployAltitude){
            deployed = true;
        }

        if(s.mode == DEPLOYMENT_HEIGHT_MODE::APOGEE && apogeeDist < s.deployAltitude){
            deployed = true;
        }

        if(deployed){
            servo2DeployCount++;
        }
        else{
            servo2DeployCount = 0;
        }

    }

    if(servo1DeployCount >= SERVO_DEPLOY_DETECT_COUNT){

        flightState.servo1DeploymentAlt = a;
        flightState.servo1DeploymentTime = t - launchTime;
        servo1.write(servo1DeploymentSetting.value().deployPosition);
        servo1Deployed = true;
    }

    if(servo2DeployCount >= SERVO_DEPLOY_DETECT_COUNT){

        flightState.servo2DeploymentAlt = a;
        flightState.servo2DeploymentTime = t - launchTime;
        servo2.write(servo2DeploymentSetting.value().deployPosition);
        servo2Deployed = true;

    }

    float v = vertSpeed.value();

    if(v < flightState.maxDescendSpeed)
        flightState.maxDescendSpeed = v;

    if(abs(v) < LANDING_DETECT_SPEED){
        landingDetectCount++;
    }
    else {
        landingDetectCount = 0;
    }

    // Only go to landed if all servos that have to be deployed have been deployed
    if(servo1DeploymentSetting.has_value() && !servo1Deployed)
        return;
    
    if(servo2DeploymentSetting.has_value() && !servo2Deployed)
        return;

    if(landingDetectCount > LANDING_DETECT_COUNT){
        state = STATES::LANDED;
    }
}

void runStateMachine(unsigned long time){

    iteration++;

    if(firstRun){
        firstRun = false;
        lastTime = time;
    }

    unsigned long dt_millis = time - lastTime;

    auto alt = getAltitude();
    auto vertSpeed = getVerticalSpeed();

    if((state == STATES::ARMED || state == STATES::ASCEND || state == STATES::DESCEND) && (iteration % FLIGHT_RECORD_INTERVAL) == 0){

        flightAltitudeBufferEnd = (flightAltitudeBufferEnd + 1) % FLIGHT_RECORD_BUFFER_SIZE;

        if(flightAltitudeBufferStart == flightAltitudeBufferEnd)
            flightAltitudeBufferStart = (flightAltitudeBufferStart + 1) % FLIGHT_RECORD_BUFFER_SIZE;

        flightAltitudeBuffer[flightAltitudeBufferEnd] = alt.value_or(std::numeric_limits<float>::quiet_NaN());
    }

    if(state == STATES::ARMED){
        runArmed(time, dt_millis, alt, vertSpeed);
        lastTime = time;
        return;
    }

    if(state == STATES::ASCEND){
        runAscend(time, dt_millis, alt, vertSpeed);
        lastTime = time;
        return;
    }

    if(state == STATES::DESCEND){
        runDescend(time, dt_millis, alt, vertSpeed);
        lastTime = time;
        return;
    }

    lastTime = time;
}

