#pragma once

#include <optional>

void initializeBmp390();

float readPressure();

float readTemperature();

float readAltitude(float seaLevel);

void setReferencePressure(float pressure);

bool checkAltitudeReady();

bool checkVertSpeedReady();

std::optional<float> getAltitude();

std::optional<float> getVerticalSpeed();

void performReadings(float dt_millis);