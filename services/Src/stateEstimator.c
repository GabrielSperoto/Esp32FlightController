/**********************************************
 * @file stateEstimator.c
 * @brief Estimates the drone attitude and state
 *        using a complementary filter and sensor
 *        measurements.
 * @author Gabriel Speroto
 ***********************************************/

#include "stateEstimator.h"
#include <math.h>

/* Macro definitions */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define COMP_FILTER_ALPHA   0.98f

#define DEG_TO_CDEG(val)    ((val) * 100.0f)
#define RAD_TO_DEG(val)     ((val) * (180.0f / (float)M_PI))

/* Private state variables */
static float s_roll_deg   = 0.0f;
static float s_pitch_deg  = 0.0f;
static float s_yaw_deg    = 0.0f;
static int16_t s_altitude = 0;

/**
 * @brief Clamps a floating-point value within signed 16-bit integer bounds.
 * @param[in] value Floating-point value to clamp.
 * @retval int16_t Clamped value within [-32768, 32767].
 */
static int16_t clamp_int16(float value)
{
    if (value > 32767.0f) {
        return 32767;
    }
    if (value < -32768.0f) {
        return -32768;
    }
    return (int16_t)lrintf(value);
}

/**
 * @brief Updates the drone state estimate using a complementary filter.
 * @param[in] sensor_out Sensor measurements and time step in seconds.
 * @retval drone_state_t Updated drone state estimate.
 */
drone_state_t stateEstimator_update(sensor_output_t sensor_out)
{
    drone_state_t state = {0};

    /* Basic protection against invalid time step */
    if (!(sensor_out.dt_s > 0.0f) || isinf(sensor_out.dt_s) || isnan(sensor_out.dt_s)) {
        state.attitude_state.phi_angle      = clamp_int16(DEG_TO_CDEG(s_roll_deg));
        state.attitude_state.theta_angle    = clamp_int16(DEG_TO_CDEG(s_pitch_deg));
        state.attitude_state.psi_angle      = clamp_int16(DEG_TO_CDEG(s_yaw_deg));
        state.altitude                      = s_altitude;
        return state;
    }

    float dt = sensor_out.dt_s;

    /* Gyroscope readings (converted from rad/s to deg/s) */
    float gx_deg_s = RAD_TO_DEG(sensor_out.gyro_rs[0]);
    float gy_deg_s = RAD_TO_DEG(sensor_out.gyro_rs[1]);
    float gz_deg_s = RAD_TO_DEG(sensor_out.gyro_rs[2]);

    /* Accelerometer readings (in m/s^2) */
    float ax = sensor_out.accel_mps2[0];
    float ay = sensor_out.accel_mps2[1];
    float az = sensor_out.accel_mps2[2];

    float acc_roll_deg  = RAD_TO_DEG(atan2f(ay, az));
    float acc_pitch_deg = RAD_TO_DEG(atan2f(-ax, sqrtf(ay * ay + az * az)));

    /* Gyroscope integration and complementary filter for roll and pitch */
    float gyro_roll_deg  = s_roll_deg  + gx_deg_s * dt;
    float gyro_pitch_deg = s_pitch_deg + gy_deg_s * dt;

    s_roll_deg  = COMP_FILTER_ALPHA * gyro_roll_deg  + (1.0f - COMP_FILTER_ALPHA) * acc_roll_deg;
    s_pitch_deg = COMP_FILTER_ALPHA * gyro_pitch_deg + (1.0f - COMP_FILTER_ALPHA) * acc_pitch_deg;

    /* Yaw estimation via gyroscope integration and tilt-compensated magnetometer */
    float roll_rad  = s_roll_deg  * ((float)M_PI / 180.0f);
    float pitch_rad = s_pitch_deg * ((float)M_PI / 180.0f);
    float mx = sensor_out.mag_ut[0];
    float my = sensor_out.mag_ut[1];
    float mz = sensor_out.mag_ut[2];

    float gyro_yaw_deg = s_yaw_deg + gz_deg_s * dt;

    if ((mx != 0.0f) || (my != 0.0f) || (mz != 0.0f)) {
        float mag_x = mx * cosf(pitch_rad) + mz * sinf(pitch_rad);
        float mag_y = mx * sinf(roll_rad) * sinf(pitch_rad)
                    + my * cosf(roll_rad)
                    - mz * sinf(roll_rad) * cosf(pitch_rad);
        float mag_yaw_deg = RAD_TO_DEG(atan2f(-mag_y, mag_x));
        s_yaw_deg = COMP_FILTER_ALPHA * gyro_yaw_deg + (1.0f - COMP_FILTER_ALPHA) * mag_yaw_deg;
    } else {
        s_yaw_deg = gyro_yaw_deg;
    }

    /* Wrap yaw angle into [-180, 180] degrees */
    while (s_yaw_deg > 180.0f)  s_yaw_deg -= 360.0f;
    while (s_yaw_deg < -180.0f) s_yaw_deg += 360.0f;

    /* Populate output state */
    state.attitude_state.phi_angle      = clamp_int16(DEG_TO_CDEG(s_roll_deg));
    state.attitude_state.theta_angle    = clamp_int16(DEG_TO_CDEG(s_pitch_deg));
    state.attitude_state.psi_angle      = clamp_int16(DEG_TO_CDEG(s_yaw_deg));

    state.attitude_state.phi_velocity   = clamp_int16(DEG_TO_CDEG(gx_deg_s));
    state.attitude_state.theta_velocity = clamp_int16(DEG_TO_CDEG(gy_deg_s));
    state.attitude_state.psi_velocity   = clamp_int16(DEG_TO_CDEG(gz_deg_s));

    state.altitude = s_altitude;

    return state;
}