#pragma once

#include "target.h"

void bleInit();
void bleNotifyStatus(bool fallen);
//void bleUpdateTarget(float *p, float *i, float *d);
void bleSendParams(float currentPitch, float motorValue);
void bleUpdateTarget(Target *target);