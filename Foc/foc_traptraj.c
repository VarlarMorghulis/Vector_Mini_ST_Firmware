#include "foc_traptraj.h"

#include "utils.h"
#include "hw_conf.h"

Traj_TypeDef Traj;

/**
	* @brief  Trapezoidal profile plan
    * @param  position: target position (rad)
    * @param  start_position: start position (rad)
	* @param  start_velocity: start velocity (rad/s)
	* @param  Vmax: maximum velocity during profile (rad/s)
	* @param  Amax: maximum unsigned acceleration (rad/(s*s))
	* @param  Dmax: maximum unsigned deceleration (rad/(s*s))
 **/
void TRAJ_plan(float position, float start_position, float start_velocity, float Vmax, float Amax, float Dmax)
{
    float distance  = position - start_position;           // Distance to travel
    float stop_dist = fast_sq(start_velocity) / (2.0f * Dmax);  // Minimum stopping distance
    float dXstop    = copy_sign(stop_dist, start_velocity); // Minimum stopping displacement
    float s         = sign_hard(distance - dXstop);        // Sign of coast velocity (if any)
    Traj.acc        = s * Amax;                            // Maximum Acceleration (signed)
    Traj.dec        = -s * Dmax;                           // Maximum Deceleration (signed)
    Traj.vel        = s * Vmax;                            // Maximum Velocity (signed)

    /* Brake at Dmax before reversing. The following profile starts at rest
       at the stopping point, even when Amax and Dmax differ. */
    Traj.t_brake = 0.0f;
    if (s * start_velocity < 0.0f) {
        Traj.t_brake = fast_abs(start_velocity) / Dmax;
        start_position += dXstop;
        distance -= dXstop;
        start_velocity = 0.0f;
    } else if (s * start_velocity > Vmax) {
        Traj.acc = Traj.dec;
    }

    // Time to accel/decel to/from Vr (cruise speed)
    Traj.t_acc = (Traj.vel - start_velocity) / Traj.acc;
    Traj.t_dec = -Traj.vel / Traj.dec;

    // Integral of velocity ramps over the full accel and decel times to get
    // minimum displacement required to reach cruising speed
    float dXmin = 0.5f * Traj.t_acc * (Traj.vel + start_velocity) + 0.5f * Traj.t_dec * Traj.vel;

    // Are we displacing enough to reach cruising speed?
    if (Traj.acc != Traj.dec && s * distance < s * dXmin) {
        // Short move (triangle profile)
        Traj.vel = s
                   * __sqrtf(fast_max((Traj.dec * fast_sq(start_velocity) + 2.0f * Traj.acc * Traj.dec * distance)
                                    / (Traj.dec - Traj.acc),
                                0.0f));
        Traj.t_acc = fast_max(0.0f, (Traj.vel - start_velocity) / Traj.acc);
        Traj.t_dec = fast_max(0.0f, -Traj.vel / Traj.dec);
        Traj.t_vel = 0.0f;
    } else {
        // Long move (trapezoidal profile)
        /* An overspeed start decelerates at Dmax on both sides of cruise.
           At the stopping distance round-off can make the coast slightly negative. */
        Traj.t_vel = fast_max(0.0f, (distance - dXmin) / Traj.vel);
    }

    // Fill in the rest of the values used at evaluation-time
    Traj.t_total        = Traj.t_brake + Traj.t_acc + Traj.t_vel + Traj.t_dec;
    Traj.start_position = start_position;
    Traj.start_velocity = start_velocity;
    Traj.end_position   = position;
    Traj.acc_distance   = start_position + start_velocity * Traj.t_acc
                        + 0.5f * Traj.acc * fast_sq(Traj.t_acc); // pos at end of accel phase

    Traj.tick         = 0;
    Traj.profile_done = false;
}

/**
	* @brief  Evaluate trapezoidal profile output
 **/
void TRAJ_eval(void)
{
    if (Traj.profile_done) {
        return;
    }

    Traj.tick++;
    float elapsed = Traj.tick * Position_Ts;
    float t = elapsed - Traj.t_brake;

    if (t < 0.0f) {
        Traj.Y   = Traj.start_position - 0.5f * Traj.dec * fast_sq(t);
        Traj.Yd  = -Traj.dec * t;
    } else if (t < Traj.t_acc) { // Accelerating
        Traj.Y   = Traj.start_position + Traj.start_velocity * t + 0.5f * Traj.acc * fast_sq(t);
        Traj.Yd  = Traj.start_velocity + Traj.acc * t;
    } else if (t < Traj.t_acc + Traj.t_vel) { // Coasting
        Traj.Y   = Traj.acc_distance + Traj.vel * (t - Traj.t_acc);
        Traj.Yd  = Traj.vel;
    } else if (elapsed < Traj.t_total) { // Deceleration
        float td = elapsed - Traj.t_total;
        Traj.Y   = Traj.end_position + 0.5f * Traj.dec * fast_sq(td);
        Traj.Yd  = Traj.dec * td;
    } else { // Final Condition
        Traj.Y            = Traj.end_position;
        Traj.Yd           = 0.0f;
        Traj.profile_done = true;
    }
}