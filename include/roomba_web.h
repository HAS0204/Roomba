#pragma once

#include <Arduino.h>

enum class WebAction : uint8_t {
  Stop,
  Advance,
  TurnLeft90,
  TurnRight90,
  TurnRight180,
  SetMotorPower,
};

using WebCommandHandler = bool (*)(WebAction action, float value);

bool initWebSocketServer(WebCommandHandler commandHandler);
void serviceWebSocket();
void handleWebSocketClients(float rpmL, float rpmR, float gyroRate,
                            float odomYaw, float fusedYaw, float realL,
                            float realR, float dutyL, float dutyR,
                            bool imuReady, bool motionActive,
                            float motorPowerLimit, float encoderX,
                            float encoderY, float encoderYaw,
                            bool encoderOdomReady);
void sendWebStatus(const char *message, bool ok);
