#ifndef AB_CAMERA_H
#define AB_CAMERA_H

/* Column-major 4x4, laid out exactly as OpenGL wants it: m[col*4 + row].
 *
 * The whole world stays in NED (x north, y east, z DOWN) -- terrain, aircraft
 * and camera alike -- and the ONLY place that convention meets OpenGL's
 * right-handed y-up clip space is mat4_lookat_ned.  One conversion site means
 * one place to get the handedness wrong, instead of one per subsystem. */
typedef struct { float m[16]; } Mat4;

Mat4 mat4_identity(void);
Mat4 mat4_mul(Mat4 a, Mat4 b);
Mat4 mat4_perspective(float fovy_rad, float aspect, float znear, float zfar);
Mat4 mat4_ortho(float l, float r, float b, float t, float n, float f);

/* Look-at built directly in NED.  `up_ned` lets the caller roll the camera
 * with the aircraft; pass (0,0,-1) for a world-levelled view. */
Mat4 mat4_lookat_ned(const float eye[3], const float target[3], const float up_ned[3]);

/* Model matrix for a body-axes mesh: rotates body -> NED using the attitude
 * quaternion (which is stored body <- NED, hence the transpose) and puts it
 * at pos_ned. */
Mat4 mat4_body_to_ned(double qw, double qx, double qy, double qz,
                      const float pos_ned[3]);

/* Rotation-only version, for transforming normals. */
Mat4 mat4_body_rot(double qw, double qx, double qy, double qz);

#endif
