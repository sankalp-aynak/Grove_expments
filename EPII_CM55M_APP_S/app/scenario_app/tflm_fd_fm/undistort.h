#pragma once

typedef struct {
    // Focal length, pixels
    float fx;
    float fy;

    // Optical center, pixels
    float cx;
    float cy;

    // Radial distortion
    float k1;
    float k2;

    // Tangential distortion
    float p1;
    float p2;

    // Radial distortion
    float k3;
} CameraIntrinsics;

//void undistort(float u, float v, const CameraIntrinsics* intrinsics, float* x, float* y);
