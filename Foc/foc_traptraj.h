#ifndef __FOC_TRAPTRAJ_H__
#define __FOC_TRAPTRAJ_H__

#include "main.h"
#include <stdbool.h>
#include "utils.h"

typedef struct
{
    // Step
    float Y;
    float Yd;
    float Ydd;

    float start_position;
    float start_velocity;
    float end_position;

    float acc;
    float vel;
    float dec;

    float acc_distance;

    float t_acc;
    float t_vel;
    float t_dec;
    float t_total;

    uint32_t tick;

    bool profile_done;
}Traj_TypeDef;

extern Traj_TypeDef Traj;

void TRAJ_plan(float position, float start_position, float start_velocity, float Vmax, float Amax, float Dmax);
void TRAJ_eval(void);

FOC_INLINE bool TRAJ_IsDone(void)
{
    return Traj.profile_done;
}

FOC_INLINE float TRAJ_Get_Y(void)
{
    return Traj.Y;
}

FOC_INLINE float TRAJ_Get_Yd(void)
{
    return Traj.Yd;
}

#endif
