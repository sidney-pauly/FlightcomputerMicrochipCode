#include <LittleFS.h>
#include <FS.h>

#define FORMAT_LITTLEFS_IF_FAILED true

void initializeLittleFS(){

    if(!LittleFS.begin()){

        Serial.println("Formatting LittleFS");

        if(!LittleFS.format()){
            Serial.println("LittleFS Mount Failed");
            return;
        }

        Serial.println("Successfully formatted LittleFS");
    }

    auto file = LittleFS.open("test", "w");

}