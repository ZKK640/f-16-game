#include "render/camera.h"
#include <math.h>
#include <string.h>

Mat4 mat4_identity(void)
{
    Mat4 r; memset(&r, 0, sizeof r);
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 mat4_mul(Mat4 a, Mat4 b)
{
    Mat4 r;
    for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) s += a.m[k*4 + row] * b.m[c*4 + k];
            r.m[c*4 + row] = s;
        }
    return r;
}

Mat4 mat4_perspective(float fovy, float aspect, float zn, float zf)
{
    Mat4 r; memset(&r, 0, sizeof r);
    float f = 1.0f / tanf(fovy * 0.5f);
    r.m[0]  = f / aspect;
    r.m[5]  = f;
    r.m[10] = (zf + zn) / (zn - zf);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * zf * zn) / (zn - zf);
    return r;
}

Mat4 mat4_ortho(float l, float r_, float b, float t, float n, float f)
{
    Mat4 r; memset(&r, 0, sizeof r);
    r.m[0]  =  2.0f / (r_ - l);
    r.m[5]  =  2.0f / (t - b);
    r.m[10] = -2.0f / (f - n);
    r.m[12] = -(r_ + l) / (r_ - l);
    r.m[13] = -(t + b) / (t - b);
    r.m[14] = -(f + n) / (f - n);
    r.m[15] = 1.0f;
    return r;
}

static void norm3(float v[3])
{
    float n = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
    if (n > 1e-9f) { v[0]/=n; v[1]/=n; v[2]/=n; }
}
static void cross3(const float a[3], const float b[3], float o[3])
{
    o[0] = a[1]*b[2] - a[2]*b[1];
    o[1] = a[2]*b[0] - a[0]*b[2];
    o[2] = a[0]*b[1] - a[1]*b[0];
}
static float dot3(const float a[3], const float b[3])
{ return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }

Mat4 mat4_lookat_ned(const float eye[3], const float target[3], const float up_ned[3])
{
    float f[3] = {target[0]-eye[0], target[1]-eye[1], target[2]-eye[2]};
    norm3(f);

    /* NED is right-handed (north x east = down), so cross(forward, up) points
     * to the viewer's right: facing north with up = -down gives east. */
    float r[3];
    cross3(f, up_ned, r);
    if (dot3(r, r) < 1e-12f) {
        /* Looking straight along the up axis; pick any perpendicular. */
        float alt[3] = {1.0f, 0.0f, 0.0f};
        cross3(f, alt, r);
        if (dot3(r, r) < 1e-12f) { float alt2[3] = {0,1,0}; cross3(f, alt2, r); }
    }
    norm3(r);

    float u[3];
    cross3(r, f, u);

    Mat4 v;
    v.m[0] = r[0]; v.m[4] = r[1]; v.m[8]  = r[2]; v.m[12] = -dot3(r, eye);
    v.m[1] = u[0]; v.m[5] = u[1]; v.m[9]  = u[2]; v.m[13] = -dot3(u, eye);
    v.m[2] = -f[0]; v.m[6] = -f[1]; v.m[10] = -f[2]; v.m[14] = dot3(f, eye);
    v.m[3] = 0.0f; v.m[7] = 0.0f; v.m[11] = 0.0f; v.m[15] = 1.0f;
    return v;
}

/* The attitude quaternion is stored body <- NED, so rotating a body-axes mesh
 * out into the world needs its transpose. */
static void quat_to_ned_from_body(double w, double x, double y, double z, float R[9])
{
    double xx=x*x, yy=y*y, zz=z*z, xy=x*y, xz=x*z, yz=y*z, wx=w*x, wy=w*y, wz=w*z;
    R[0] = (float)(1-2*(yy+zz)); R[1] = (float)(2*(xy-wz));   R[2] = (float)(2*(xz+wy));
    R[3] = (float)(2*(xy+wz));   R[4] = (float)(1-2*(xx+zz)); R[5] = (float)(2*(yz-wx));
    R[6] = (float)(2*(xz-wy));   R[7] = (float)(2*(yz+wx));   R[8] = (float)(1-2*(xx+yy));
}

Mat4 mat4_body_to_ned(double qw, double qx, double qy, double qz, const float pos[3])
{
    float R[9];
    quat_to_ned_from_body(qw, qx, qy, qz, R);
    Mat4 m; memset(&m, 0, sizeof m);
    m.m[0]=R[0]; m.m[1]=R[3]; m.m[2]=R[6];
    m.m[4]=R[1]; m.m[5]=R[4]; m.m[6]=R[7];
    m.m[8]=R[2]; m.m[9]=R[5]; m.m[10]=R[8];
    m.m[12]=pos[0]; m.m[13]=pos[1]; m.m[14]=pos[2];
    m.m[15]=1.0f;
    return m;
}

Mat4 mat4_body_rot(double qw, double qx, double qy, double qz)
{
    float z[3] = {0,0,0};
    return mat4_body_to_ned(qw, qx, qy, qz, z);
}
