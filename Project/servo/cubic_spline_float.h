/*
 * cubic_spline.h
 *
 *  Created on: 2020年1月13日
 *      Author: liufang
 */

#ifndef CUBIC_SPLINE_FLOAT_H_
#define CUBIC_SPLINE_FLOAT_H_

#include <stdint.h>
#include  "include_c.h"



#ifndef LEBAI_FPT
#define LEBAI_FPT float
#endif


#ifdef __cplusplus
extern "C"{
#endif 

void servo_interpolation(void);  
void servo_interpolation_init(void);
  
/** An cubic spline interpolation for servo cycle.
 * This algorithm also can be used in trajectory system if necessary.
 *
 */

/**
 * @brief  Coefficient for the spline a*x^3 + b*x^2 +c*x + d.
 * 
 */
typedef struct
{
    LEBAI_FPT a, b, c, d;
} CUBIC_SPLINE_COEFFICIENT_FLOAT;

/**
 * @brief core data strucut for the algorithm, store all the necessary data.
 * 
 */
typedef struct
{

    // trajectory cycle time in nano seconds
    LEBAI_FPT traj_time;

    // if we set the trajectory cycle time
    uint8_t traj_time_set;

    // rate for servo cycle and trajectory cycle.
    uint32_t rate;

    // if we set the rate
    uint8_t rate_set;

    // the interval time nano seconds for algorithm
    LEBAI_FPT interval_time;

    // current interpolation time in nano seconds, for internal use.
    LEBAI_FPT interpolate_time;

    // all four cached points in pulse * 10000
    LEBAI_FPT p0, p1, p2, p3;

    // two way points pulse * 10000
    LEBAI_FPT way_p0, way_p1;

    //two way points velocity pulse / s * 10000
    LEBAI_FPT vel_p0, vel_p1;

    // flag for filled.
    uint8_t filled;

    // flag for feed request
    uint8_t need_next_point;

    // computed coeffient
    CUBIC_SPLINE_COEFFICIENT_FLOAT coeff;
} CUBIC_SPLINE_STRUCT_FLOAT;

/**
 * @brief  Initialize the cubic spline data, this will set everything to zero.
 * 
 * @param cs cubic spline data
 * @return int8_t return 0 if succuss, return -1 if failed.
 */

extern int8_t CubicSplineInit(CUBIC_SPLINE_STRUCT_FLOAT * cs);

/**
 * @brief Set the trajectory cycle time.
 * 
 * @param cs cubic spline data 
 * @param time the trajectory controller cycle time
 * @return int8_t return 0 if succuss, return -1 if failed.
 */
extern int8_t CubicSplineSetTrajTime(CUBIC_SPLINE_STRUCT_FLOAT * cs, LEBAI_FPT time);

/**
 * @brief Get the Traj Time object
 * @param cs cubic spline data
 * 
 * @return traj time in nano seconds. 
 */
extern uint32_t CubicSplineGetTrajTime(CUBIC_SPLINE_STRUCT_FLOAT * cs);

/**
 * @brief Set the cycle rate, which is how many cycles update in a trajectory time.
 * @param cs cubic spline data
 * 
 * @param rate 
 * @return int8_t 
 */
extern int8_t CubicSplineSetRate(CUBIC_SPLINE_STRUCT_FLOAT * cs, uint32_t rate);

/**
    * @brief Get the rate of cycle.
    * @param cs cubic spline data
    * 
    * @return get the rate, if not initialized or set, return zero. 
    */
extern uint32_t CubicSplineGetRate(CUBIC_SPLINE_STRUCT_FLOAT * cs);

/**
   * @brief Get the servo cycle time based on traj_time / rate.
   * @param cs cubic spline data
   * 
   * @return LEBAI_FPT  servo cycle time
   */
extern uint32_t CubicSplineGetIntervalTime(CUBIC_SPLINE_STRUCT_FLOAT * cs);

/**
   * @brief add a new trajectory point.
   * @param cs cubic spline data
   * 
   * @return int8_t return 0 if success, return -1 if failed.
   */
extern int8_t CubicSplineAddPoint(CUBIC_SPLINE_STRUCT_FLOAT * cs, LEBAI_FPT p);

/**
* @brief offset all the cubic spline data.
* 
* @param cs cubic spline data
* @param offset set an offset for all the cubic spline system data.
* @return int return 0 if success, return -1 if failed.
*/
extern int8_t CubicSplineOffset(CUBIC_SPLINE_STRUCT_FLOAT * cs, LEBAI_FPT offset);

/**
* @brief return if the spline data is filled. 
* If the spline data is not filled, the algorithm is not working.
* 
* @param cs cubic spline data
* 
* @return uint8_t return 1 if filled, return 0 if failed.s
*/
extern uint8_t CubicSplineFilled(CUBIC_SPLINE_STRUCT_FLOAT * cs);

/**
   * @brief Run the interpolation process, position, velocity, acceleration and jerk are outputed as pointer parameters.
   *  
   * @param cs cubic spline data
   * @param p position output
   * @param v velocity output
   * @param a acceleration output
   * @param j jerk output
   * @return position output
   */
extern LEBAI_FPT CubicSplineInterpolate(CUBIC_SPLINE_STRUCT_FLOAT *cs, LEBAI_FPT *p, LEBAI_FPT *v, LEBAI_FPT *a, LEBAI_FPT *j);

/**
   * @brief Check if we need another trajectory point.
   * 
   * @param cs cubic spline data
   * @return int return 1 means we need another point, return 0 means we don't need.
   */
extern uint8_t CubicSplineNeedNextPoint(CUBIC_SPLINE_STRUCT_FLOAT *cs);
 
/**
   * @brief set all algorithm data to 0
   * 
   * @param cs cubic spline data
   * @return int8_t 
   */
extern int8_t CubicSplineClear(CUBIC_SPLINE_STRUCT_FLOAT *cs);

#ifdef __cplusplus
}
#endif

#endif /* CUBIC_SPLINE_FLOAT_H_ */
