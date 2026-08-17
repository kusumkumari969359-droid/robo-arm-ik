// ik_math.js — pure inverse-kinematics math for a 2-link planar robot arm.
// No DOM dependency, so this file can be tested standalone (Node or browser).

/**
 * Analytical 2-link inverse kinematics using the law of cosines.
 * @param {number} x target x, relative to the arm's base (shoulder joint)
 * @param {number} y target y, relative to the base
 * @param {number} L1 length of the first link (shoulder -> elbow)
 * @param {number} L2 length of the second link (elbow -> end effector)
 * @param {boolean} elbowUp choose the "elbow up" solution (there are 2 valid solutions in general)
 * @returns {{theta1:number, theta2:number, reachable:boolean, x:number, y:number}}
 *   theta1/theta2 in radians. If the target is out of reach, the arm is
 *   pointed at it fully stretched (or folded) instead of erroring out.
 */
function solveIK(x, y, L1, L2, elbowUp = true) {
  let d = Math.hypot(x, y);
  const maxReach = L1 + L2;
  const minReach = Math.abs(L1 - L2);
  let reachable = true;

  if (d > maxReach) {
    reachable = false;
    const scale = maxReach / d;
    x *= scale;
    y *= scale;
    d = maxReach;
  } else if (d < minReach) {
    reachable = false;
    if (d < 1e-6) {
      // Target is exactly at the base with L1 != L2 — nudge to avoid divide-by-zero.
      x = minReach || 0.0001;
      y = 0;
      d = Math.abs(x);
    } else {
      const scale = minReach / d;
      x *= scale;
      y *= scale;
      d = minReach;
    }
  }

  let cosTheta2 = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  cosTheta2 = Math.max(-1, Math.min(1, cosTheta2)); // clamp for float safety
  let theta2 = Math.acos(cosTheta2);
  if (elbowUp) theta2 = -theta2;

  const theta1 = Math.atan2(y, x) - Math.atan2(L2 * Math.sin(theta2), L1 + L2 * Math.cos(theta2));

  return { theta1, theta2, reachable, x, y };
}

/** Forward kinematics: given joint angles, where are the elbow and end-effector? */
function forwardKinematics(theta1, theta2, L1, L2) {
  const elbowX = L1 * Math.cos(theta1);
  const elbowY = L1 * Math.sin(theta1);
  const endX = elbowX + L2 * Math.cos(theta1 + theta2);
  const endY = elbowY + L2 * Math.sin(theta1 + theta2);
  return { elbowX, elbowY, endX, endY };
}

function toDeg(rad) {
  return (rad * 180) / Math.PI;
}

// Export for Node (used by tests); in the browser these are just plain globals.
if (typeof module !== "undefined" && module.exports) {
  module.exports = { solveIK, forwardKinematics, toDeg };
}
