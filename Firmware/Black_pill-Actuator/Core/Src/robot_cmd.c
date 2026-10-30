#include "robot_cmd.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdbool.h>

/* ---------- configuration: edit to match the web UI / your wiring ---------- */
static const struct {
    const char *name;     /* command key sent by the UI */
    uint8_t     pca_ch;   /* PCA9685 channel the servo is plugged into */
} SERVO_TABLE[] = {
    { "BASE",  0 },
    { "ARM1",  1 },
    { "ARM2",  2 },
    { "WRIST", 3 },
    { "JAW",   4 },
};
#define NUM_SERVOS  (sizeof(SERVO_TABLE) / sizeof(SERVO_TABLE[0]))

#define SERVO_TICK_MS     20      /* servo ramp update period */
#define SERVO_STEP_SCALE  0.5f    /* deg per tick = speed_step(1-10) * this */
#define DEFAULT_SPEED     5
#define LINE_MAX          32
/* --------------------------------------------------------------------------- */

static PCA9685_t *g_pca;
static DCMotor_t *g_rail;

static float   cur[NUM_SERVOS];
static float   tgt[NUM_SERVOS];
static uint8_t spd[NUM_SERVOS];
static bool    known[NUM_SERVOS];    /* false until the first command: jump straight there */
static bool    first[NUM_SERVOS];    /* first command received, angle not written yet */
static uint8_t turn;                 /* servo whose turn it is: servos move one at a time, 0 -> 4 */
static uint32_t last_tick;

void RobotCmd_Init(PCA9685_t *pca, DCMotor_t *rail)
{
    g_pca  = pca;
    g_rail = rail;
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        cur[i] = tgt[i] = 90.0f;
        spd[i] = DEFAULT_SPEED;
        known[i] = false;
        first[i] = false;
    }
    turn = 0;
    last_tick = HAL_GetTick();
}

void RobotCmd_EmergencyStop(void)
{
    DCMotor_Stop(g_rail);                         /* motor coasts, controller disabled */
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        tgt[i] = cur[i];                          /* freeze arm in place, keep holding */
        if (first[i]) {                           /* never written yet: cancel, don't move it */
            first[i] = false;
            known[i] = false;
        }
    }
}

static void handle_servo(uint8_t i, bool is_speed, float value)
{
    if (is_speed) {
        if (value < 1) value = 1;
        if (value > 10) value = 10;
        spd[i] = (uint8_t)value;
        return;
    }
    if (value < 0) value = 0;
    if (value > (float)g_pca->servo_range_deg) value = (float)g_pca->servo_range_deg;

    tgt[i] = value;
    if (!known[i]) {                              /* first command: no ramp from a guessed angle, */
        known[i] = true;                          /* it jumps straight there when its turn comes  */
        first[i] = true;
    }
}

static void handle_line(char *line)
{
    char *colon = strchr(line, ':');
    char *val_str = "";
    if (colon) { *colon = 0; val_str = colon + 1; }
    float value = (float)atof(val_str);

    /* ---- no-argument commands ---- */
    if (strcmp(line, "STOP") == 0 || strcmp(line, "ESTOP") == 0) {
        RobotCmd_EmergencyStop();
        return;
    }

    /* ---- rail ---- */
    if (strcmp(line, "RAIL") == 0) {
        DCMotor_SetTargetMm(g_rail, value * 10.0f);
        return;
    }
    if (strcmp(line, "RAIL_SPD") == 0) {
        if (value < 0) value = 0;
        if (value > 255) value = 255;
        g_rail->max_duty = (int16_t)(value * DCMOTOR_DUTY_MAX / 255.0f);
        return;
    }
    if (strcmp(line, "RAIL_ZERO") == 0) {
        DCMotor_ZeroPosition(g_rail);
        return;
    }

    /* ---- servos: NAME or NAME_SPD ---- */
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
        size_t n = strlen(SERVO_TABLE[i].name);
        if (strncmp(line, SERVO_TABLE[i].name, n) != 0) continue;
        if (line[n] == 0)                      { handle_servo(i, false, value); return; }
        if (strcmp(line + n, "_SPD") == 0)     { handle_servo(i, true,  value); return; }
    }
    /* unknown command: ignored */
}

void RobotCmd_Feed(uint8_t b)
{
    static char    line[LINE_MAX];
    static uint8_t len = 0;
    static bool    overflow = false;

    if (b == '\r') return;

    if (b == '\n') {
        if (!overflow && len > 0) {
            line[len] = 0;
            handle_line(line);
        }
        len = 0;
        overflow = false;
        return;
    }

    if (len < LINE_MAX - 1) line[len++] = (char)toupper(b);
    else overflow = true;                         /* too long: drop the whole line */
}

void RobotCmd_Update(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - last_tick) < SERVO_TICK_MS) return;
    last_tick = now;

    /* servos move in turns (0 -> 4): find the next one, starting at the
       current turn, that still has somewhere to go. The others wait. */
    uint8_t i = turn, n;
    for (n = 0; n < NUM_SERVOS; n++, i = (i + 1) % NUM_SERVOS) {
        if (known[i] && (first[i] || cur[i] != tgt[i])) break;
    }
    if (n == NUM_SERVOS) return;                  /* nothing to do */
    turn = i;

    if (first[i]) {                               /* first command ever: jump to the angle */
        cur[i] = tgt[i];
        first[i] = false;
    } else {
        float step = (float)spd[i] * SERVO_STEP_SCALE;
        float diff = tgt[i] - cur[i];

        if (diff > step)       cur[i] += step;
        else if (diff < -step) cur[i] -= step;
        else                   cur[i] = tgt[i];
    }

    PCA9685_SetServoAngle(g_pca, SERVO_TABLE[i].pca_ch, cur[i]);

    if (cur[i] == tgt[i]) turn = (i + 1) % NUM_SERVOS;   /* done: next servo's turn */
}
