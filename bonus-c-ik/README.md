# Bonus: IK Solver in C

The same 2-link inverse-kinematics math as the web app's `ik_math.js`, written
in C — useful if a client wants this logic running on a microcontroller/embedded
system rather than in a browser.

## Compile
```
gcc ik_solver.c -o ik_solver -lm
```

## Use
```
./ik_solver <target_x> <target_y> <link1_length> <link2_length>
```

Example:
```
./ik_solver 90 80 100 80
```

Prints the shoulder/elbow angles needed to reach that point, and whether the
target was actually reachable (if not, the arm reaches as close as it can).
