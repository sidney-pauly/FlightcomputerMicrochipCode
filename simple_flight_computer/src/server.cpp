#include <server.h>
#include <ESPAsyncWebServer.h>
#include <bmp_interface.h>
#include <state_machine.h>

void onNotFound(AsyncWebServerRequest *request){
    // Handle Unknown Request
    request->send(404);
}

void proccessManualServoRequest(AsyncWebServerRequest *request, int servoNum){

    String url = request->url();

    unsigned int lastDashPos = url.lastIndexOf("/");

    if (lastDashPos < 0 || lastDashPos >= url.length())
    {
        request->send(400);
        return;
    }

    int pos = url.substring(lastDashPos + 1).toInt();

    if(setServoManual(servoNum, pos)){   
        char resp[100];
        sprintf(resp, "Success. Angle %i\n", pos);
        request->send(200, "text/plain", resp);
        return;
    }

    request->send(400, "text/plain", "Servo could not be set as flight computer is armed");
}

void processSetServoDeployment(AsyncWebServerRequest *request, int servoNum){

    if (!request->hasParam("alt"))
    {
        request->send(400, "text/plain", "Please provide an deployment altitude with ?alt=x\n");
        return;
    }

    if (!request->hasParam("mode"))
    {
        request->send(400, "text/plain", "Please provide an deployment mode with ?mode=x, options are \"ABSOLUTE\", \"LAUNCH\", \"APOGEE\"\n");
        return;
    }

    if (!request->hasParam("angle"))
    {
        request->send(400, "text/plain", "Please provide an deployment angle with ?angle=x\n");
        return;
    }

    String modeString = request->getParam("mode")->value();
    auto mode = stringToMode(modeString);

    if (!mode.has_value())
    {
        request->send(400, "text/plain", "Invalid mode options are: \"ABSOLUTE\", \"LAUNCH\", \"APOGEE\"\n");
        return;
    }

    float alt = request->getParam("alt")->value().toFloat();
    int angle = request->getParam("angle")->value().toInt();

    setServoDeployment(servoNum, angle, mode.value(), alt);

    char resp[200];
    sprintf(resp, "Success. Alt=%.2f mode=%s angle=%i\n", alt, modeString.c_str(), angle);

    request->send(200, "text/plain", resp);
}

void setupWebServer(AsyncWebServer *server){

    server->on("/print_flight_report", HTTP_GET, [](AsyncWebServerRequest *request)
    {
        auto state = getFlightState();
        auto report = getCurrentFlightReport();

        char resp[300];

        sprintf(resp, "State: %s; Launch alt: %.2f m; Apogee: %.2f m %.2f s; Max ascend speed: %.2f m/s; Max descend speed: %.2f m/s;\n", stateToString(state).c_str(), report.launchAlt.value_or(0), report.apogee.value_or(0), ((double)report.apogeeTime.value_or(0))/1000, report.maxAscendSpeed, report.maxDescendSpeed);

        request->send(200, "text/plain", resp); 
    });

    server->on("/arm", HTTP_GET, [](AsyncWebServerRequest *request)
    {
        int res = arm();

        if (res == 0)
        {
            request->send(200, "text/plain", "success\n");
            return;
        }

        request->send(400, "text/plain", "failure\n");
    });

    server->on("/reset", HTTP_GET, [](AsyncWebServerRequest *request)
    {
        reset();
        request->send(200, "text/plain", "success\n"); 
    });

    server->on("/get_alt", HTTP_GET, [](AsyncWebServerRequest *request)
    {

        auto alt = getAltitude();

        if(!alt.has_value()){
            request->send(400, "text/plain", "Altitude unavailable\n");
            return;
        }

        char resp[200];
        sprintf(resp, "%.2f\n", alt.value());

        request->send(200, "text/plain", resp); 
    });

    server->on("/servo/1/set_deployment", HTTP_GET, [](AsyncWebServerRequest *request)
    { 
        processSetServoDeployment(request, 1); 
    });

    server->on("/servo/2/set_deployment", HTTP_GET, [](AsyncWebServerRequest *request)
    { 
        processSetServoDeployment(request, 2); 
    });

    server->on("/servo/1/set_manual/*", HTTP_GET, [](AsyncWebServerRequest *request)
    {
        Serial.println("Received servo 1 request");
        proccessManualServoRequest(request, 1); 
    });

    server->on("/servo/2/set_manual/*", HTTP_GET, [](AsyncWebServerRequest *request)
    {
        Serial.println("Received servo 2 request");
        proccessManualServoRequest(request, 2); 
    });

    server->on("/full_flight_data", HTTP_GET, [](AsyncWebServerRequest *request)
    {

        int* sentStage = new int();
        int* dataIndex = new int(getFlightAltitudeBufferStart());

        int end = getFlightAltitudeBufferEnd() < getFlightAltitudeBufferStart() ? FLIGHT_RECORD_BUFFER_SIZE + getFlightAltitudeBufferEnd() : getFlightAltitudeBufferEnd();

        AsyncWebServerResponse *response = request->beginChunkedResponse(
            "application/json",
            [sentStage, dataIndex, end](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
            // index = how many bytes already sent

            char* charBuffer = (char*)buffer;
            

            STATES flightState;
            FlightReport flightReport;
            std::optional<DeploymentSetting> servoSetting;

            int len = 0;

            if(*sentStage == 0){

                flightState = getFlightState();
                flightReport = getCurrentFlightReport();

                len += sprintf(charBuffer, "{\"state\":\"%s\",", stateToString(flightState).c_str());
                len += sprintf(charBuffer + len, "\"launchAlt\":%.2f,", flightReport.launchAlt.value_or(0));
                len += sprintf(charBuffer + len, "\"apogee\":%.2f,", flightReport.apogee.value_or(0));
                len += sprintf(charBuffer + len, "\"apogeeTime\":%.2f,", ((float)flightReport.apogeeTime.value_or(0))/1000);

                *sentStage = 1;
                return len;
            }

            if(*sentStage == 1){

                flightState = getFlightState();
                flightReport = getCurrentFlightReport();

                len += sprintf(charBuffer + len, "\"maxAscendSpeed\":%.2f,", flightReport.maxAscendSpeed);
                len += sprintf(charBuffer + len, "\"maxDescendSpeed\":%.2f,", flightReport.maxDescendSpeed);

                *sentStage = 2;
                return len;
            }

            if(*sentStage == 2){

                flightState = getFlightState();
                flightReport = getCurrentFlightReport();
                servoSetting = getDeploymentSetting(1);

                len += sprintf(charBuffer + len, "\"servos\":{\"1\":");

                if(servoSetting.has_value()){

                    charBuffer[len] = '{';
                    len++;

                    DeploymentSetting s = servoSetting.value();

                    len += sprintf(charBuffer + len, "\"deploymentAlt\":%.2f,", flightReport.servo1DeploymentAlt.value_or(0));
                    len += sprintf(charBuffer + len, "\"deploymentTime\":%.2f,", ((float)flightReport.servo1DeploymentTime.value_or(0))/1000);

                    len += sprintf(charBuffer + len, "\"mode\":\"%s\",", modeToString(s.mode).c_str());
                    len += sprintf(charBuffer + len, "\"setDeploymentAlt\":%.2f,", s.deployAltitude);
                    len += sprintf(charBuffer + len, "\"deploymentAngle\":%i", s.deployPosition);

                    charBuffer[len] = '}';
                    len++;
                    charBuffer[len] = ',';
                    len++;
                }
                else{
                    len += sprintf(charBuffer + len, "null,");
                }
             
                *sentStage = 3;
                return len;
            }

            if(*sentStage == 3){

                flightState = getFlightState();
                flightReport = getCurrentFlightReport();
                servoSetting = getDeploymentSetting(2);

                len += sprintf(charBuffer + len, "\"2\":");

                if(servoSetting.has_value()){

                    charBuffer[len] = '{';
                    len++;

                    DeploymentSetting s = servoSetting.value();

                    len += sprintf(charBuffer + len, "\"deploymentAlt\":%.2f,", flightReport.servo1DeploymentAlt.value_or(0));
                    len += sprintf(charBuffer + len, "\"deploymentTime\":%.2f,", ((float)flightReport.servo1DeploymentTime.value_or(0))/1000);

                    len += sprintf(charBuffer + len, "\"mode\":\"%s\",", modeToString(s.mode).c_str());
                    len += sprintf(charBuffer + len, "\"setDeploymentAlt\":%.2f,", s.deployAltitude);
                    len += sprintf(charBuffer + len, "\"deploymentAngle\":%i", s.deployPosition);

                    charBuffer[len] = '}';
                    len++;
                }
                else{
                    len += sprintf(charBuffer + len, "null");
                }

                charBuffer[len] = '}';
                len++;
                charBuffer[len] = ',';
                len++;
             
                *sentStage = 4;
                return len;
            }

            if(*sentStage == 4){

                flightState = getFlightState();
                flightReport = getCurrentFlightReport();

                len += sprintf(charBuffer + len, "\"launchIndex\":%i,", max(getLaunchDetectFlightBufferIndex() - getFlightAltitudeBufferStart(), 0));
                len += sprintf(charBuffer + len, "\"dataRateMs\":%i,", FLIGHT_RECORD_INTERVAL * BMP_POLL_RATE);

                len += sprintf(charBuffer + len, "\"data\":[");

                *sentStage = 5;
                return len;
            }

            if(*sentStage == 5){

                int curIndex = *dataIndex;
                float* dataBuffer = getFlightAltitudeBuffer();

                while(len <= ((int) maxLen)-32 && curIndex < end){

                    // print last number without trailing comma
                    if(curIndex < end - 1)
                        len += sprintf(charBuffer + len, "%.2f,", dataBuffer[curIndex % FLIGHT_RECORD_BUFFER_SIZE]);
                    else
                        len += sprintf(charBuffer + len, "%.2f", dataBuffer[curIndex % FLIGHT_RECORD_BUFFER_SIZE]);
                    curIndex++;
                }

                *dataIndex = curIndex;

                if(len == 0)
                    *sentStage = 6;

            }

            if(*sentStage == 6){

                charBuffer[0] = ']';
                charBuffer[1] = '}';

                len = 2;

                *sentStage = 7;
            }


            // Last iteration -> clean up
            if(len == 0){
                delete sentStage;
                delete dataIndex;
            }


            return len;
        });


        request->send(response);
    });



    server->on("/set_reference_pressure/*", HTTP_GET, [](AsyncWebServerRequest *request)
    {
        String url = request->url();

        unsigned int lastDashPos = url.lastIndexOf("/");

        if (lastDashPos < 0 || lastDashPos >= url.length())
        {
            request->send(400);
            return;
        }

        float pressure = url.substring(lastDashPos + 1).toFloat();
        setReferencePressure(pressure);
        request->send(200, "text/plain", "success");
    });



    server->onNotFound(onNotFound);
}
