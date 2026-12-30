#ifndef SERVO_MOTOR_H_
#define SERVO_MOTOR_H_

/**
 * Sets the steering angle.
 * @param steering  -1.0 = full left, 0.0 = straight ahead, +1.0 = full right.
 *                  Values outside this range are clamped.
 */
void setSteering(float steering);

#endif /* SERVO_MOTOR_H_ */
