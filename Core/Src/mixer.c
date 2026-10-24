#include "mixer.h"
#include "clamp.h"

void mixer_mix(float throttle, float roll, float pitch, float yaw, float max_out, float out[4]) {
    // Roll, pitch and yaw factor per motor. Yaw: the frame turns against its props,
    // so nose right speeds up the CCW pair (M1, M4).
    static const float MIX[4][3] = {
        {-1.0f, -1.0f, +1.0f}, // M1 rear right, CCW
        {-1.0f, +1.0f, -1.0f}, // M2 front right, CW
        {+1.0f, -1.0f, -1.0f}, // M3 rear left, CW
        {+1.0f, +1.0f, +1.0f}, // M4 front left, CCW
    };

    for (int i = 0; i < 4; i++) {
        // Plain clipping: a correction past a limit is partly lost. Airmode comes later,
        // and must spread against max_out, which is why the ceiling lives here.
        out[i] = clampf(throttle + roll * MIX[i][0] + pitch * MIX[i][1] + yaw * MIX[i][2], 0.0f, max_out);
    }
}
