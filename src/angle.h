#pragma once

#define PI 3.14159265f

/* The angle of the point (x, y), from -PI to PI. Polynomial from Cephes' atanf. */
static inline float angle_of(float y, float x) {
    float ax = __builtin_fabsf(x), ay = __builtin_fabsf(y);
    float low = ax < ay ? ax : ay, high = ax < ay ? ay : ax;
    if (high <= 0) return 0;
    float t = low / high, base = 0;
    if (t > 0.41421356f) { /* tan(PI / 8) */
        base = PI / 4;
        t = (t - 1) / (t + 1);
    }
    float z = t * t;
    float angle = base + t + t * z * (((8.05374449538e-2f * z - 1.38776856032e-1f) * z
                                       + 1.99777106478e-1f) * z - 3.33329491539e-1f);
    if (ay > ax) angle = PI / 2 - angle;
    if (x < 0) angle = PI - angle;
    return y < 0 ? -angle : angle;
}
