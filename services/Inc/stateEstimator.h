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
 #include "drone_types.h"

typedef struct {
    float accel_mps2[3]; 
    float gyro_rs[3];
    float mag_ut[3];     
    float dt_s;          
} sensor_output_t;

 /**
 * @brief state estimator update
 * @param[in] state drone state (linear and angular position)
 * @param[in] out output vector (controller actions)
 * @retval 1 in sucess, 0 in failure
*/

drone_state_t stateEstimator_update(sensor_output_t sensor_out);

 #endif /*SERVICES_INC_STATE_ESTIMATOR_H*/