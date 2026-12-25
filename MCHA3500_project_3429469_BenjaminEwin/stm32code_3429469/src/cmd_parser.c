#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>
#include <inttypes.h> // For PRIxx and SCNxx macros
#include "stm32f4xx_hal.h" // to import UNUSED() macro
#include "cmd_line_buffer.h"
#include "cmd_parser.h"
#include "pendulum.h"
#include "data_logging.h"
#include "controller.h"
#include "motor.h"
#include "observer.h"
#include "IMU.h"
#include "drive.h"

static float pot_value = 0.0;
#define REV_COUNT 1974.0f

#ifndef M_PI
    #define M_PI 3.14159265358979323846f
#endif

// Type for each command table entry
typedef struct
{
    void (*func)(int argc, char *argv[]);   // Command function pointer
    const char * cmd;                       // Command name
    const char * args;                      // Command arguments syntax
    const char * help;                      // Command description
} CMD_T;

// Forward declaration for built-in commands
static void _help(int argc, char *argv[]);
static void _reset(int argc, char *argv[]);
static void drive_cmd(int argc, char *argv[]);
static void drive_stop_cmd(int argc, char *argv[]);
static void drive_status_cmd(int argc, char *argv[]);
static void leanff_cmd(int argc, char *argv[]);
static void motor_set_voltage(int argc, char *argv[]);
static void motor_set_velocity(int argc, char *argv[]);
static void motor_get_velocity(int argc, char *argv[]);
static void motor_get_torque(int argc, char *argv[]);
static void motor_get_rotation(int argc, char *argv[]);
static void observer_get_xhat(int argc, char *argv[]);
static void _cmd_updateControl(int argc, char *argv[]);
static void print_motor_data(int argc, char *argv[]);
static void print_IMU_data(void);
static float conv_enc_to_angle(float enc_count);
void print_ADC(void);

// Modules that provide commands
#include "heartbeat_cmd.h"

// Command table
static CMD_T cmd_table[] =
{
    {_help                          , "help"        , ""                          , "Displays this help message"               } ,
    {_reset                         , "reset"       , ""                          , "Restarts the system."                     } ,
    {heartbeat_cmd                  , "heartbeat"   , "[start|stop]"              , "Get status or start/stop heartbeat task"  } ,
    {motor_set_voltage              , "setVoltage"  , "[V]"                       , "Sets a desired voltage to motors"         } ,
    {motor_set_velocity             , "setVelocity" , "[w]"                       , "Sets a desired velocity to motors"        } ,
    {motor_get_velocity             , "getVelocity" , ""                          , "Gets a velocity from motors"              } ,
    {motor_get_torque               , "getTorque"   , "[V]"                       , "Gets a torque from rig"                   } ,
    {motor_get_rotation             , "getRotation" , ""                          , "Gets encoder counts + wheel angle (rad)"  } ,
    {observer_get_xhat              , "getXhat"     , ""                          , "Gets the estimated states from observer"  } ,
    {logging_start                  , "getLog"      , ""                          , "Logs to the serial monitor"               } ,
    {imu_logging_start              , "IMU_Log"     , ""                          , "Logs IMU data to the serial monitor"      } ,
    {motor_logging_start            , "MOTOR_Log"   , ""                          , "Logs motor data to the serial monitor"    } ,
    {print_motor_data               , "getMotorData", "[V]"                       , "Prints motor data to the serial monitor"  } ,
    {print_IMU_data                 , "getIMUData"  , ""                          , "Prints IMU data to the serial monitor"    } ,
    {print_ADC                      , "getADC"      , ""                          , "Prints ADC data to the serial monitor"    } ,
    {_cmd_updateControl             , "getControl"  , "[x1] [x2] [x3]"            , "Gets controller value"                    } ,
    {drive_cmd                      , "drive"       , "[v m/s] [turn rad/s]"      , "Drive while balancing (repeat < 0.5 s)"   } ,
    {drive_stop_cmd                 , "stop"        , ""                          , "Stop driving"                             } ,
    {drive_status_cmd               , "status"      , ""                          , "Drive / balance status"                   } ,
    {leanff_cmd                     , "leanff"      , "[deg]"                     , "Get/set drive lean feed-forward (0 = off)" } ,
};

enum {CMD_TABLE_SIZE = sizeof(cmd_table)/sizeof(CMD_T)};
enum {CMD_MAX_TOKENS = 5};      // Maximum number of tokens to process (command + arguments)

// Command function definitions

static void _print_chip_pinout(void);

void drive_cmd(int argc, char *argv[])
{
    if (argc != 3) { printf("usage: drive <v m/s> <turn rad/s>\n"); return; }
    drive_command(strtof(argv[1], NULL), strtof(argv[2], NULL), DRIVE_SRC_SERIAL);
    printf("ok\n");
}

void drive_stop_cmd(int argc, char *argv[])
{
    UNUSED(argc);
    UNUSED(argv);
    drive_stop(DRIVE_SRC_SERIAL);
    printf("ok\n");
}

void leanff_cmd(int argc, char *argv[])
{
    if (argc > 1) ctrl_set_th_ff(strtof(argv[1], NULL) * 0.01745329f);
    printf("leanff %.2f deg\n", (double)(ctrl_get_th_ff() * 57.29578f));
}

void drive_status_cmd(int argc, char *argv[])
{
    UNUSED(argc);
    UNUSED(argv);
    char buf[200];
    drive_status(buf, sizeof buf);
    printf("%s", buf);
}

extern volatile float    motor_hold_test_v;   /* observer_task.c HOLD_V_TEST */
extern volatile uint32_t motor_hold_test_seq;

void motor_set_voltage(int argc, char *argv[])
{
    float V = (argc > 1) ? atof(argv[1]) : 0.0f;
    motor_hold_test_v = V;
    motor_hold_test_seq++;

    motor_A_apply_voltage(V);
    motor_B_apply_voltage(V);

    /* Print values to the serial terminal */
    printf("Motor voltage set to: %f V\n", V);
}


void motor_set_velocity(int argc, char *argv[])
{
    float w = atof(argv[1]);

    motor_apply_speed(w);

    /* Print values to the serial terminal */
    printf("Motor velocity set to: %f rad/s\n", w);
}


void motor_get_velocity(int argc, char *argv[])
{
    /* Supress compiler warnings for unused arguments */
    UNUSED(argc);
    UNUSED(argv);

    /* Print values to the serial terminal */
    printf("Motor speed: %f rad/s\n", observer_speed);
}


void motor_get_torque(int argc, char *argv[])
{
    float V = atof(argv[1]);
    motor_A_apply_voltage(V);

    float CURR_1, CURR_2, BATTERY_V, TORQUE;
    motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V, &TORQUE);
    /* Print values to the serial terminal */
    printf("%f, %f\n", TORQUE, CURR_1);
}


void motor_get_rotation(int argc, char *argv[])
{
    /* Supress compiler warnings for unused arguments */
    UNUSED(argc);
    UNUSED(argv);

    int32_t enc_a = motor_encoder_getValue_A();
    int32_t enc_b = motor_encoder_getValue_B();

    float rotation_a = ((float)enc_a/REV_COUNT) * 2 * M_PI;
    float rotation_b = ((float)enc_b/REV_COUNT) * 2 * M_PI;

    /* Print values to the serial terminal. Counts are int32_t (printing them
       with %f gave garbage). Raw counts: encoder B is mirror-mounted, so its
       count and rotation run opposite to A for the same wheel motion. */
    printf("Enc A: %ld, Enc B: %ld, Rotation A: %.4f rad, Rotation B: %.4f rad (B mirror-signed)\n",
           (long)enc_a, (long)enc_b, (double)rotation_a, (double)rotation_b);
}


void observer_get_xhat(int argc, char *argv[])
{
    /* Supress compiler warnings for unused arguments */
    UNUSED(argc);
    UNUSED(argv);

    float _xhat[3];
    get_xhat_vel(&_xhat);

    /* Print values to the serial terminal */
    printf("Phi: %f  |  Theta: %f  |  P_Theta: %f\n", _xhat[0], _xhat[1], _xhat[2]);
}


void _help(int argc, char *argv[])
{
    UNUSED(argv);
    printf(
        "\n"
        "\n"
    );

    _print_chip_pinout();
    
    printf("\n");

    // Describe argument syntax using POSIX.1-2008 convention
    // see http://pubs.opengroup.org/onlinepubs/9699919799/basedefs/V1_chap12.html
    switch (argc)
    {
    case 1:
        printf(
            "   Command Arguments            Description\n"
            "-------------------------------------------\n"
        );
        for (int i = 0; i < CMD_TABLE_SIZE; i++)
        {
            printf("%10s %-20s %s\n", cmd_table[i].cmd, cmd_table[i].args, cmd_table[i].help);
        }
        // printf("\nFor more information, enter help followed by the command name\n\n");
        break;
    case 2:
        printf("Not yet implemented.\n\n");
        // TODO: Scan command table, and lookup extended help string.
        break;
    default:
        printf("help is expecting zero or one argument.\n\n");
    }
}

void _reset(int argc, char *argv[])
{
    UNUSED(argc);
    UNUSED(argv);
    // Reset the system
    HAL_NVIC_SystemReset();
}

void _print_chip_pinout(void)
{
    printf(
        "Pin configuration:\n"
        "\n"
        "       .---------------------------------------.\n"
        " PC10--|  1  2 --PC11              PC9--  1  2 |--PC8\n"
        " PC12--|  3  4 --PD2               PB8--  3  4 |--PC6\n"
        "  VDD--|  5  6 --E5V               PB9--  5  6 |--PC5\n"
        "BOOT0--|  7  8 --GND              AVDD--  7  8 |--U5V\n"
        "   NC--|  9 10 --NC                GND--  9 10 |--NC\n"
        "   NC--| 11 12 --IOREF             PA5-- 11 12 |--PA12\n"
        " PA13--| 13 14 --RESET             PA6-- 13 14 |--PA11\n"
        " PA14--| 15 16 --+3v3              PA7-- 15 16 |--PB12\n"
        " PA15--| 17 18 --+5v               PB6-- 17 18 |--NC\n"
        "  GND--| 19 20 --GND               PC7-- 19 20 |--GND\n"
        "  PB7--| 21 22 --GND               PA9-- 21 22 |--PB2\n"
        " PC13--| 23 24 --VIN               PA8-- 23 24 |--PB1\n"
        " PC14--| 25 26 --NC               PB10-- 25 26 |--PB15\n"
        " PC15--| 27 28 --PA0               PB4-- 27 28 |--PB14\n"
        "  PH0--| 29 30 --PA1               PB5-- 29 30 |--PB13\n"
        "  PH1--| 31 32 --PA4               PB3-- 31 32 |--AGND\n"
        " VBAT--| 33 34 --PB0              PA10-- 33 34 |--PC4\n"
        "  PC2--| 35 36 --PC1               PA2-- 35 36 |--NC\n"
        "  PC3--| 37 38 --PC0               PA3-- 37 38 |--NC\n"
        "       |________                   ____________|\n"
        "                \\_________________/\n"
    );
}

// Command parser and dispatcher

static int _makeargv(char *s, char *argv[], int argvsize);

#ifdef NO_LD_WRAP
void cmd_parse(char *) __asm__("___real_cmd_parse");
#endif

void cmd_parse(char * cmd)
{
    if (cmd == NULL)
    {
        printf("ERROR: Tried to parse NULL command pointer\n");
        return;
    }
    else if (*cmd == '\0') // Empty command string
    {
        return;
    }

    // Tokenise command string
    char *argv[CMD_MAX_TOKENS];
    int argc = _makeargv(cmd, argv, CMD_MAX_TOKENS);

    // Execute corresponding command function
    for (int i = 0; i < CMD_TABLE_SIZE; i++)
    {
        if (strcmp(argv[0], cmd_table[i].cmd) == 0)
        {
            cmd_table[i].func(argc, argv);
            return;
        }
    }

    // Command not found
    printf("Unknown command: \"%s\"\n", argv[0]);
}

// Command tokeniser

int _makeargv(char *s, char *argv[], int argvsize)
{
    char *p = s;
    int argc = 0;

    for(int i = 0; i < argvsize; ++i)
    {
        // skip leading whitespace
        while (isspace(*p))
            p++;

        if(*p != '\0')
            argv[argc++] = p;
        else
        {
            argv[argc] = NULL;
            break;
        }

        // scan over arg
        while(*p != '\0' && !isspace(*p))
            p++;

        // terminate arg
        if(*p != '\0' && i < argvsize - 1)
            *p++ = '\0';
    }

    return argc;
}


static void _cmd_updateControl(int argc, char *argv[])
{
    // Check for correct input arguments
    if(argc != 4)
    {
        printf("Incorrect arguments\n");
    }
    else
    {
        float x1 = atof(argv[1]);
        float x2 = atof(argv[2]);
        float x3 = atof(argv[3]);
        /* TODO: Update states using ctrl_set_xi functions */
        ctrl_set_x1(x1);
        ctrl_set_x2(x2);
        ctrl_set_x3(x3);
        /* TODO: Update controller value */
        ctrl_update();
        /* Print control action */
        printf("%f\n", getControl());
    }
}

static void print_motor_data(int argc, char *argv[])
{
    // Check for correct input arguments
    if(argc != 2)
    {
        printf("Incorrect arguments. %d arguments detected\n", argc);
    }
    else
    {
        float V = atof(argv[1]);
        motor_A_apply_voltage(V);
        motor_B_apply_voltage(V);
        float CURR_1, CURR_2, BATTERY_V, TORQUE;
        motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V, &TORQUE);

        printf("%f, %f\n", (CURR_1+CURR_2)/2, observer_speed);
    }
}

static void print_IMU_data(void)
{
    // print angle, velocity, botAngle
    IMU_read();
    double Theta_Y = get_acc_angleY();
    float GyroY = get_gyroY();
    int32_t enc_count_A = motor_encoder_getValue_A();
    float botAngle = conv_enc_to_angle((float)enc_count_A);
    printf("%f, %f, %f\n", Theta_Y, GyroY, botAngle);
}

static float conv_enc_to_angle(float enc_count)
{
    float angle = 2.0f * M_PI * enc_count / REV_COUNT;
    return angle;
}

void print_ADC(void)
{
    float CURR_1, CURR_2, BATTERY_V, TORQUE;
    motor_poll_ADC(&CURR_1, &CURR_2, &BATTERY_V, &TORQUE);

    printf("%f, %f\n", (CURR_1+CURR_2)/2, BATTERY_V);
}
