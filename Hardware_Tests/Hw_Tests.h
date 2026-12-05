#pragma once

#include "sts_servo.h"

/** Runs the suite once. Returns 0 if the run passed and 1 if it failed. */
uint8_t STS_RunIntegrationTests(sts_servo_t *servo);
void    STS_RunStressTest(sts_servo_t *servo, uint32_t iterations);

