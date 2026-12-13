/**********************************************
 * @file stateEstimator.h
 * @brief uses a complementary filter and the
          drone sensor's output to estimate its
          state (linear and angular position and velocity)
 * @author Gabriel Speroto
 ***********************************************/

 #ifndef SERVICES_INC_STATE_ESTIMATOR_H
 #define SERVICES_INC_STATE_ESTIMATOR_H

 #include <stdint.h>

struct attitude_state_t{
    int16_t phi_angle,
    int16_t theta_anle,
    int16_t psi_angle,
    int16_t phi_velocity,
    int16_t theta_velocity,
    int16_t psi_velocity;
};

struct drone_state_t {
    attitude_state_t attitude_state,
    int16_t altitude;
};

 /**
 * @brief attitude controller loop
 * @param[in] state drone state (linear and angular position)
 * @param[in] out output vector (controller actions)
 * @retval 1 in sucess, 0 in failure
*/

drone_state_t stateEstimator_task(void *parameters);

 #endif /*SERVICES_INC_STATE_ESTIMATOR_H*/