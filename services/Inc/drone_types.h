/****************************************************
 * @file drone_types.h
 * @brief header files with some types and strutuctures
          use by services layer
 * @author Gabriel S. Speroto
 *****************************************************/

/*attitude state of the drone*/
  typedef struct{
    int16_t phi_angle,
    int16_t theta_anle,
    int16_t psi_angle,
    int16_t phi_velocity,
    int16_t theta_velocity,
    int16_t psi_velocity;
} attitude_state_t;


/*drone altitude and attitude state*/
typdef struct {
    attitude_state_t attitude_state,
    uint16_t altitude;
} drone_state_t;