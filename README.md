# Robo-Arm Inverse Kinematics Visualizer

An interactive 2-link robot arm you can control two ways: manually (sliders)
or by clicking where you want the end effector to go, with the app solving
the joint angles automatically (inverse kinematics).

## How to run
Just double-click `index.html`. No install, no server.

## How to use
- **Manual (FK) mode**: drag the "Shoulder angle" / "Elbow angle" sliders —
  this is forward kinematics (angles in, position out).
- **Click Target (IK) mode**: click or drag anywhere on the canvas — the app
  computes the joint angles needed to reach that point (inverse kinematics:
  position in, angles out). Dashed circles show the arm's min/max reach; if
  you click outside them, the arm stretches/folds as close as it can and the
  status panel flags it as "Out of reach".
- Adjust "Link 1 length" / "Link 2 length" to reshape the arm.
- Toggle "Elbow-up solution" to see the other valid IK solution for the same
  target (there are always two ways to bend the elbow to reach one point).

## How the math works
Analytical 2-link IK using the law of cosines — a standard, exact (not
iterative/approximate) method for 2-link arms. The same algorithm is
implemented twice: `ik_math.js` (used by the web app) and
`bonus-c-ik/ik_solver.c` (a C command-line version) — verified to produce
identical results for the same inputs.

## Files
```
06-robo-arm-ik/
├── index.html
├── style.css
├── ik_math.js       # pure IK/FK math, testable standalone
├── script.js         # canvas rendering + UI wiring
└── bonus-c-ik/
    └── ik_solver.c    # optional: same math in C
```

## Portfolio / Freelance Notes
This is a strong piece for robotics/mechatronics/simulation gigs — it shows
you understand both the math (inverse kinematics, a genuinely non-trivial
topic) and how to visualize it interactively. Mention "inverse kinematics"
and "robotics simulation" in your gig — these are specific, searched-for
terms that generalist portfolios rarely have.
