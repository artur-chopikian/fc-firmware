#ifndef MIXER_H
#define MIXER_H

// Quad X mixer: throttle plus three corrections in, four motor commands out.
// Pure math, no HAL, so it builds into the firmware and into the host tests.
//
// Props-out, seen from above:
//     front
//  M4 (CCW)   M2 (CW)
//  M3 (CW)    M1 (CCW)
//     rear
//
// Signs follow the body frame: roll + is right side down, pitch + is nose up,
// yaw + is nose right. Derived for this aircraft, not copied from ArduPilot,
// which flew it with the props turning the other way.

// throttle: 0 (stopped) to 1 (full).
// roll, pitch, yaw: corrections from the rate PID, same scale as throttle.
// out[0..3]: M1..M4, each 0 to 1.
void mixer_mix(float throttle, float roll, float pitch, float yaw, float out[4]);

#endif
