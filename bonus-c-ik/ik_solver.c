/*
 * ik_solver.c — the same 2-link inverse-kinematics math as ik_math.js,
 * implemented in C. Optional/bonus: shows the algorithm in a systems
 * language too, useful if a client wants this running on a microcontroller
 * or embedded system rather than in a browser.
 *
 * Compile:
 *   gcc ik_solver.c -o ik_solver -lm
 *
 * Usage:
 *   ./ik_solver <target_x> <target_y> <link1_length> <link2_length>
 *
 * Example:
 *   ./ik_solver 90 80 100 80
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

typedef struct {
    double theta1;   // radians
    double theta2;   // radians
    int reachable;
} IKResult;

static double clampd(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Analytical 2-link IK via the law of cosines — mirrors ik_math.js's solveIK(). */
IKResult solve_ik(double x, double y, double L1, double L2, int elbow_up) {
    IKResult result;
    result.reachable = 1;

    double d = hypot(x, y);
    double max_reach = L1 + L2;
    double min_reach = fabs(L1 - L2);

    if (d > max_reach) {
        result.reachable = 0;
        double scale = max_reach / d;
        x *= scale;
        y *= scale;
        d = max_reach;
    } else if (d < min_reach) {
        result.reachable = 0;
        if (d < 1e-6) {
            x = min_reach;
            y = 0;
            d = fabs(x);
        } else {
            double scale = min_reach / d;
            x *= scale;
            y *= scale;
            d = min_reach;
        }
    }

    double cos_theta2 = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    cos_theta2 = clampd(cos_theta2, -1.0, 1.0);
    double theta2 = acos(cos_theta2);
    if (elbow_up) theta2 = -theta2;

    double theta1 = atan2(y, x) - atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));

    result.theta1 = theta1;
    result.theta2 = theta2;
    return result;
}

void forward_kinematics(double theta1, double theta2, double L1, double L2, double *end_x, double *end_y) {
    double elbow_x = L1 * cos(theta1);
    double elbow_y = L1 * sin(theta1);
    *end_x = elbow_x + L2 * cos(theta1 + theta2);
    *end_y = elbow_y + L2 * sin(theta1 + theta2);
}

int main(int argc, char *argv[]) {
    if (argc != 5) {
        fprintf(stderr, "Usage: %s <target_x> <target_y> <link1_length> <link2_length>\n", argv[0]);
        return 1;
    }

    double tx = atof(argv[1]);
    double ty = atof(argv[2]);
    double L1 = atof(argv[3]);
    double L2 = atof(argv[4]);

    if (L1 <= 0 || L2 <= 0) {
        fprintf(stderr, "Link lengths must be positive.\n");
        return 1;
    }

    IKResult r = solve_ik(tx, ty, L1, L2, 1);

    double end_x, end_y;
    forward_kinematics(r.theta1, r.theta2, L1, L2, &end_x, &end_y);

    printf("Target:      (%.2f, %.2f)\n", tx, ty);
    printf("Reachable:   %s\n", r.reachable ? "yes" : "no (clamped to nearest reachable point)");
    printf("Shoulder t1: %.2f deg\n", r.theta1 * 180.0 / M_PI);
    printf("Elbow t2:    %.2f deg\n", r.theta2 * 180.0 / M_PI);
    printf("End effector actually lands at: (%.2f, %.2f)\n", end_x, end_y);

    return 0;
}
