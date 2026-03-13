#include "cubic_spline_float.h"
#include <math.h>
#include <stdio.h>


struct State
{
    LEBAI_FPT t;
    LEBAI_FPT pose;
    LEBAI_FPT vel;
    LEBAI_FPT acc;
};

float interpolate_pose[100];
uint16_t interpolate_count;
uint32_t rate;
CUBIC_SPLINE_STRUCT_FLOAT cs;

//internal functions
static CUBIC_SPLINE_COEFFICIENT_FLOAT createCoeff(LEBAI_FPT p0, LEBAI_FPT v0,
			      LEBAI_FPT pn, LEBAI_FPT vn, LEBAI_FPT delta_time)
{
    CUBIC_SPLINE_COEFFICIENT_FLOAT retval;
    // printf("create coeff delta_time %f\n",delta_time);

    retval.d = p0;
    retval.c = v0;
    retval.b = 3.0 * (pn - p0) / (delta_time * delta_time) - (2.0 * v0 + vn) / delta_time;
    retval.a = (vn - v0) / (3.0 * (delta_time * delta_time)) - (2.0 * retval.b) / (3.0 * delta_time);
    return retval;
}


static LEBAI_FPT interpolatePose(CUBIC_SPLINE_COEFFICIENT_FLOAT coeff, LEBAI_FPT t)
{
    // printf("interpolatePose time %f\n", t);
    LEBAI_FPT pose = coeff.a * (t * t * t) + coeff.b * (t * t) + coeff.c * t + coeff.d;
    // printf("interpolatePose time %f a %f pose %f\n", t, coeff.a, pose);
    return pose;
}


static LEBAI_FPT interpolateVel(CUBIC_SPLINE_COEFFICIENT_FLOAT coeff, LEBAI_FPT t)
{
    return 3.0 * coeff.a * (t * t) + 2.0 * coeff.b * t + coeff.c;
}

static LEBAI_FPT interpolateAcc(CUBIC_SPLINE_COEFFICIENT_FLOAT coeff, LEBAI_FPT t)
{
    return 6.0 * coeff.a * t + 2.0 * coeff.b;
}

static LEBAI_FPT interpolateJerk(CUBIC_SPLINE_COEFFICIENT_FLOAT coeff, LEBAI_FPT t)
{
    return 6.0 * coeff.a;
}

static LEBAI_FPT computeWayPoint(LEBAI_FPT p1, LEBAI_FPT p2, LEBAI_FPT p3)
{
    return (p1 + 4 * p2 + p3) / 6;
}

static LEBAI_FPT computeVelPoint(LEBAI_FPT p1, LEBAI_FPT p2, LEBAI_FPT t)
{
    if (t <= 0)
    {
        return 0.0;
    }
    else
    {
        return (p2 - p1) / (2.0 * t);
    }
}

int8_t CubicSplineInit(CUBIC_SPLINE_STRUCT_FLOAT * cs)
{
    cs->traj_time_set = 0;
    cs->rate_set = 0;
    cs->traj_time_set = 0;
    cs->rate = 0;
    cs->interval_time = 0;
    cs->interpolate_time = 0;
    cs->filled = 0;
    return 0;
}


int8_t CubicSplineSetTrajTime(CUBIC_SPLINE_STRUCT_FLOAT * cs, LEBAI_FPT time)
{
    cs->traj_time = time;
    cs->traj_time_set = 1;
    if (cs->traj_time_set  && cs->rate_set)
    {
        cs->interval_time = time / cs->rate;
    }
    return 0;
}

uint32_t CubicSplineGetTrajTime(CUBIC_SPLINE_STRUCT_FLOAT * cs)
{    
    if (!cs->traj_time_set)
    {
        return 0.0;
    }
    return cs->traj_time;
}

int8_t CubicSplineSetRate(CUBIC_SPLINE_STRUCT_FLOAT * cs, uint32_t rate)
{
    if (rate <= 0)
    {
        return -1;
    }

    cs->rate = rate;
    cs->rate_set = 1;
    if (cs->traj_time_set && cs->rate_set)
    {
        cs->interval_time = cs->traj_time / cs->rate;
    }
    return 0;
}

uint32_t CubicSplineGetRate(CUBIC_SPLINE_STRUCT_FLOAT * cs)
{
     if (!cs->rate_set)
    {
        return 0;
    }

    return cs->rate;   
}

uint32_t CubicSplineGetIntervalTime(CUBIC_SPLINE_STRUCT_FLOAT * cs)
{
    if (cs->traj_time_set && cs->rate_set)
    {
        cs->interval_time;
    }
    else
    {
        cs->interval_time = 0;
    }

    return cs->interval_time;
}

int8_t CubicSplineAddPoint(CUBIC_SPLINE_STRUCT_FLOAT * cs, LEBAI_FPT p)
{
    if (!cs->traj_time_set || !cs->rate_set)
    {
        return -1;
    }
    if (!cs->need_next_point)
    {
        return -1;
    }
    // printf("filled %d\n",cs->filled);
    if (!cs->filled)
    {
        cs->p0 = p;
        cs->p1 = p;
        cs->p2 = p;
        cs->p3 = p;
        cs->filled = 1;        
    }
    else
    {
        cs->p0 = cs->p1;
        cs->p1 = cs->p2;
        cs->p2 = cs->p3;
        cs->p3 = p;
    }

    cs->way_p0 = computeWayPoint(cs->p0, cs->p1, cs->p2);
    cs->way_p1 = computeWayPoint(cs->p1, cs->p2, cs->p3);
    cs->vel_p0 = computeVelPoint(cs->p0, cs->p2,  cs->traj_time);
    cs->vel_p1 = computeVelPoint(cs->p1, cs->p3,  cs->traj_time);
    cs->coeff = createCoeff(cs->way_p0, cs->vel_p0, cs->way_p1,  cs->vel_p1, cs->traj_time);
    // printf("abcd %f %f %f %f\n",cs->coeff.a ,cs->coeff.b ,cs->coeff.c ,cs->coeff.d);
    cs->interpolate_time = 0;
    cs->need_next_point = 0;

    return 0;   
}


int8_t CubicSplineOffset(CUBIC_SPLINE_STRUCT_FLOAT *cs, LEBAI_FPT offset)
{
    // offset *= 120000;
    if (!cs->traj_time_set || !cs->rate_set)
    {
        return -1;
    }

    cs->p0 += offset;
    cs->p1 += offset;
    cs->p2 += offset;
    cs->p3 += offset;
    cs->way_p0 += offset;
    cs->way_p1 += offset;
    cs->coeff.d += offset;
    return 0;
}

uint8_t CubicSplineFilled(CUBIC_SPLINE_STRUCT_FLOAT * cs)
{
    return cs->filled;
}

LEBAI_FPT CubicSplineInterpolate(CUBIC_SPLINE_STRUCT_FLOAT *cs, LEBAI_FPT *p, LEBAI_FPT *v, LEBAI_FPT *a, LEBAI_FPT *j)
{
    LEBAI_FPT retval;

    if (!cs->traj_time_set|| !cs->rate_set)
    {
        return 0;
    }

    if (cs->need_next_point)
    {
        CubicSplineAddPoint(cs, cs->p3);
    }

    retval = interpolatePose(cs->coeff, cs->interpolate_time);
    // printf("retval %f %f\n", cs->interpolate_time, retval);
    if (p)
    {
        *p = retval;
    }
    if (v)
    {
        *v = interpolateVel(cs->coeff, cs->interpolate_time);
    }
    if (a)
    {
        *a = interpolateAcc(cs->coeff, cs->interpolate_time);
    }
    if (j)
    {
        *j = interpolateJerk(cs->coeff, cs->interpolate_time);
    }

    cs->interpolate_time += cs->interval_time;

    if (fabs(cs->traj_time - cs->interpolate_time) < 0.5 * cs->interval_time)
    {
        cs->need_next_point = 1;
        
    }

    return retval;    
}
uint8_t CubicSplineNeedNextPoint(CUBIC_SPLINE_STRUCT_FLOAT *cs)
{
    return cs->need_next_point;
}

int8_t CubicSplineClear(CUBIC_SPLINE_STRUCT_FLOAT *cs)
{
    cs->p0 = cs->p1 = cs->p2 = cs->p3 = 0.0;
    cs->way_p0 = cs->way_p1 = 0.0;
    cs->vel_p0 = cs->vel_p1 = 0.0;
    cs->filled = 0.0;
    cs->need_next_point = 1;
    cs->coeff.a = 0.0;
    cs->coeff.b = 0.0;
    cs->coeff.c = 0.0;
    cs->coeff.d = 0.0;
    return 0;
}

//void servo_interpolation(void)
//{
//  float traj_period = 0.01;
//  //float servo_period = 0.000125;
//  
//  CUBIC_SPLINE_STRUCT_FLOAT cs;
//  if (0 != CubicSplineInit(&cs))
//  {
//  }
//  
//  if (0 != CubicSplineSetTrajTime(&cs, traj_period))
//  {
//  }
//  
//  rate = 80;//traj_period / servo_period;
//  
//  if (0 != CubicSplineSetRate(&cs, rate))
//  {
//  }
//  if (CubicSplineNeedNextPoint(&cs))
//  {
//    CubicSplineAddPoint(&cs, 0);
//  }
//
//  while (CubicSplineNeedNextPoint(&cs) == 0)
//  {                                      
//    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
//    interpolate_count ++;
//  }
//  CubicSplineAddPoint(&cs, 100);
//  interpolate_count = 0;
//  while (CubicSplineNeedNextPoint(&cs) == 0)
//  {                                      
//    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
//    interpolate_count ++;
//  }
//  CubicSplineAddPoint(&cs, 100);
//  interpolate_count = 0;
//  while (CubicSplineNeedNextPoint(&cs) == 0)
//  {                                      
//    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
//    interpolate_count ++;
//  }
//  CubicSplineAddPoint(&cs, 100);
//  interpolate_count = 0;
//  while (CubicSplineNeedNextPoint(&cs) == 0)
//  {                                      
//    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
//    interpolate_count ++;
//  }
//  CubicSplineAddPoint(&cs, 100);
//}

void servo_interpolation(void)
{
  while (CubicSplineNeedNextPoint(&cs) == 0)
  {                                      
    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
    interpolate_count ++;
  }
  CubicSplineAddPoint(&cs, 100);
  interpolate_count = 0;
  while (CubicSplineNeedNextPoint(&cs) == 0)
  {                                      
    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
    interpolate_count ++;
  }
  CubicSplineAddPoint(&cs, 100);
  interpolate_count = 0;
  while (CubicSplineNeedNextPoint(&cs) == 0)
  {                                      
    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
    interpolate_count ++;
  }
  CubicSplineAddPoint(&cs, 100);
  interpolate_count = 0;
  while (CubicSplineNeedNextPoint(&cs) == 0)
  {                                      
    interpolate_pose[interpolate_count] = CubicSplineInterpolate(&cs, 0, 0, 0, 0);
    interpolate_count ++;
  }
  CubicSplineAddPoint(&cs, 100);
}

void servo_interpolation_init(void)
{
  CubicSplineInit(&cs);
  CubicSplineSetTrajTime(&cs, 0.01);
  CubicSplineSetRate(&cs, 80);
  CubicSplineAddPoint(&cs, (float)stPosLoop.joint_encoder);
}