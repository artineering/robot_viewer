/**
 * Position servo for joints simulated from a URDF.
 *
 * Each moving joint has a MuJoCo velocity motor whose force is limited by the
 * URDF <limit effort>. This turns a position target (what the joint slider
 * sets) into that motor's velocity command, limited by <limit velocity>,
 * so a wheel turned by half a turn on the slider rolls the robot forward by
 * half a wheel circumference at no more than the wheel's rated speed.
 */

/** Position loop gain, 1/s: the joint closes ~63% of the gap in 0.2 s. */
export const POSITION_GAIN = 5;

/**
 * @param {{velocity: number, lower: number, upper: number}} joint
 * @param {number} target - position target (rad or m)
 * @param {number} position - current position (rad or m)
 * @returns {number} velocity command (rad/s or m/s)
 */
export function servoVelocity(joint, target, position) {
    const goal = Math.min(joint.upper, Math.max(joint.lower, target));
    const command = POSITION_GAIN * (goal - position);
    return Math.max(-joint.velocity, Math.min(joint.velocity, command));
}
