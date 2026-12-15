/**********************************************
 * @file flightController.h
 * @brief Implements the PID controller loop for attitude control.
 * @author Gabriel Speroto
 ***********************************************/

#ifndef SERVICES_INC_FLIGHT_CONTROLLER_H
#define SERVICES_INC_FLIGHT_CONTROLLER_H

#include <stdint.h>
#include "dorne_types.h"

#define KP_GAIN
#define KD_GAIN
#define KD_LP_FILTER
#define KI_GAIN


struct outputVector_t {
    uint16_t u1;
    uint16_t u2;
    uint16_t u3;
    uint16_t u4;
};

/**
 * @brief attitude controller loop
 * @param[in] state drone state (linear and angular position)
 * @param[in] out output vector (controller actions)
 * @retval 1 in sucess, 0 in failure
*/

uint8_t attitudeController(attitude_state_t *current_state, attitude_state_t *desired_state, outputVector_t out);

/**
 * @brief altitude controller loop
          This function requires a distance sensor (e.g lidar sensor) to
          determine the drone altitude
 * @param[in] state drone state (linear and angular position)
 * @param[in] out output vector (controller actions)
 * @retval 1 in sucess, 0 in failure
*/

uint8_t altitudeController(uint16_t current_altitude, uint16_t desired_altitude, outputVector_t out);

#endif SERVICES_INC_FLIGHT_CONTROLLER_H /*SERVICES_INC_FLIGHT_CONTROLLER_H*/
