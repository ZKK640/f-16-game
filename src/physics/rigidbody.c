#include "physics/rigidbody.h"

V3 rb_Iw(const Inertia *I, V3 w)
{
    return v3(I->Ixx * w.x - I->Ixz * w.z,
              I->Iyy * w.y,
             -I->Ixz * w.x + I->Izz * w.z);
}

V3 rb_solve(const Inertia *I, V3 M)
{
    /* The y row decouples; the x-z block is a 2x2 solve with determinant
     * Ixx*Izz - Ixz^2 (positive for any physically realisable body). */
    double det = I->Ixx * I->Izz - I->Ixz * I->Ixz;
    return v3((I->Izz * M.x + I->Ixz * M.z) / det,
               M.y / I->Iyy,
              (I->Ixz * M.x + I->Ixx * M.z) / det);
}

Quat rb_qdot(Quat q, V3 w)
{
    /* qdot = 0.5 * q * (0, w).  The body-rate quaternion multiplies on the
     * RIGHT.  This is not a matter of taste:
     *
     *   right multiply -> w is interpreted in the BODY frame
     *   left  multiply -> w is interpreted in the REFERENCE frame
     *
     * With the left form the aircraft pitches about the world's lateral axis
     * instead of its own.  Rolled ninety degrees and pulling, the nose rises
     * toward the sky rather than swinging round the horizon -- the aeroplane
     * behaves as though it were on rails in the world frame.
     *
     * Wings level the two forms are IDENTICAL, which is why this survived
     * every trim, takeoff, limiter and load-factor test: they are all flown
     * upright or symmetric.  Rotation conventions can only be tested from a
     * non-trivial attitude, and flight_test now does exactly that.
     */
    Quat wq = {0.0, w.x, w.y, w.z};
    Quat d = quat_mul(q, wq);
    d.w *= 0.5; d.x *= 0.5; d.y *= 0.5; d.z *= 0.5;
    return d;
}
