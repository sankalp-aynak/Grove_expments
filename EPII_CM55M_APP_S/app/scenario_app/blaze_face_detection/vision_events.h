#pragma once

#include <stdint.h>

#define VISION_EVENT_FACE_COORDINATES 600

#define MAX_TRACKED_FACES 8

#pragma pack(push, 1)
// (0,0,0) is camera optical center, x is along camera u-axis, y is along camera v-axis, and z points forward.
typedef struct 
{ 
    float x;
    float y;
    float z;
} Coordinate3d;

typedef struct
{
    uint32_t num_faces;
    Coordinate3d face_coords[MAX_TRACKED_FACES];
    float speaking_prob[MAX_TRACKED_FACES];
}  VisionEventFaceCoordinates;

#pragma pack(pop)
