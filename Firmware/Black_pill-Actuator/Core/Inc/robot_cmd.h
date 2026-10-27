#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "pca9685.h"
#include "dcmotor.h"
#include <stdint.h>

/*
 * Text protocol (one command per line, '\n' terminated, '\r' ignored):
 *
 *   RAIL:<cm>          rail target position, absolute, in cm
 *   RAIL_SPD:<0-255>   rail speed limit (PWM)
 *   RAIL_ZERO:0        current rail position becomes 0 cm
 *   BASE:<deg>         servo target angle      BASE_SPD:<1-10>  servo speed step
 *   ARM1 / ARM2 / WRIST / JAW  same pattern
 *   STOP               emergency stop: rail stops, servos freeze where they are
 *
 * Keys are case-insensitive. Edit the table in robot_cmd.c to match the UI.
 */

void RobotCmd_Init(PCA9685_t *pca, DCMotor_t *rail);
void RobotCmd_Feed(uint8_t byte);     /* call for every byte received from the ESP */
void RobotCmd_Update(void);           /* call every main-loop pass (moves servos smoothly) */
void RobotCmd_EmergencyStop(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_CMD_H */
