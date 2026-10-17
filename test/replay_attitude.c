// Runs attitude.c over samples from a log. Driven by tools/attitude_replay.py:
// stdin  records of 7 little-endian floats: dt, gx, gy, gz, ax, ay, az
// stdout records of 2 floats: roll, pitch (rad) after each update
#include <stdio.h>

#include "attitude.h"

int main(void) {
    struct attitude att;
    float in[7];
    attitude_init(&att);
    while (fread(in, sizeof in, 1, stdin) == 1) {
        attitude_update(&att, &in[1], &in[4], in[0]);
        float out[2] = {att.roll, att.pitch};
        fwrite(out, sizeof out, 1, stdout);
    }
    return 0;
}
