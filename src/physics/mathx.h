/* Double-precision vector / quaternion helpers for the flight dynamics.
 *
 * Deliberately NOT cglm: cglm is single precision, and a 32-bit position that
 * has drifted 100 km downrange has ~1 cm of resolution left, which shows up as
 * jitter in the ground reaction model.  cglm is used on the render side only.
 */
#ifndef AB_MATHX_H
#define AB_MATHX_H

#include <math.h>

typedef struct { double x, y, z; } V3;
typedef struct { double w, x, y, z; } Quat;   /* body <- reference */

static inline V3 v3(double x, double y, double z) { V3 v = {x, y, z}; return v; }
static inline V3 v3add(V3 a, V3 b) { return v3(a.x+b.x, a.y+b.y, a.z+b.z); }
static inline V3 v3sub(V3 a, V3 b) { return v3(a.x-b.x, a.y-b.y, a.z-b.z); }
static inline V3 v3scl(V3 a, double s) { return v3(a.x*s, a.y*s, a.z*s); }
static inline double v3dot(V3 a, V3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static inline V3 v3cross(V3 a, V3 b) {
    return v3(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
}
static inline double v3len(V3 a) { return sqrt(v3dot(a, a)); }

static inline Quat quat_ident(void) { Quat q = {1,0,0,0}; return q; }

static inline Quat quat_mul(Quat a, Quat b) {
    Quat r;
    r.w = a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z;
    r.x = a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y;
    r.y = a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x;
    r.z = a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w;
    return r;
}

static inline Quat quat_norm(Quat q) {
    double n = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (n < 1e-12) return quat_ident();
    double s = 1.0 / n;
    Quat r = {q.w*s, q.x*s, q.y*s, q.z*s};
    return r;
}

static inline Quat quat_conj(Quat q) { Quat r = {q.w, -q.x, -q.y, -q.z}; return r; }

/* Rotate a vector from the reference frame into the body frame. */
static inline V3 quat_rot_ref2body(Quat q, V3 v) {
    /* v' = q* (0,v) q, for q defined as body<-ref */
    double w = q.w, x = q.x, y = q.y, z = q.z;
    double xx=x*x, yy=y*y, zz=z*z, xy=x*y, xz=x*z, yz=y*z, wx=w*x, wy=w*y, wz=w*z;
    V3 r;
    r.x = (1-2*(yy+zz))*v.x + 2*(xy+wz)*v.y     + 2*(xz-wy)*v.z;
    r.y = 2*(xy-wz)*v.x     + (1-2*(xx+zz))*v.y + 2*(yz+wx)*v.z;
    r.z = 2*(xz+wy)*v.x     + 2*(yz-wx)*v.y     + (1-2*(xx+yy))*v.z;
    return r;
}

/* Rotate a vector from the body frame out into the reference frame. */
static inline V3 quat_rot_body2ref(Quat q, V3 v) {
    return quat_rot_ref2body(quat_conj(q), v);
}

/* Euler angles (rad) from the body<-NED quaternion: roll, pitch, yaw. */
static inline void quat_to_euler(Quat q, double *roll, double *pitch, double *yaw) {
    double w=q.w, x=q.x, y=q.y, z=q.z;
    double sp = -2.0 * (x*z - w*y);
    if (sp >  1.0) sp =  1.0;
    if (sp < -1.0) sp = -1.0;
    *pitch = asin(sp);
    *roll  = atan2(2.0*(y*z + w*x), 1.0 - 2.0*(x*x + y*y));
    *yaw   = atan2(2.0*(x*y + w*z), 1.0 - 2.0*(y*y + z*z));
}

static inline Quat quat_from_euler(double roll, double pitch, double yaw) {
    double cr = cos(roll*0.5),  sr = sin(roll*0.5);
    double cp = cos(pitch*0.5), sp = sin(pitch*0.5);
    double cy = cos(yaw*0.5),   sy = sin(yaw*0.5);
    Quat q;
    q.w = cr*cp*cy + sr*sp*sy;
    q.x = sr*cp*cy - cr*sp*sy;
    q.y = cr*sp*cy + sr*cp*sy;
    q.z = cr*cp*sy - sr*sp*cy;
    return q;
}

#endif
