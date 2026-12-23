#include "IMU.h"
#include "tm_stm32_mpu6050.h"
#include "tm_stm32_i2c.h"
#include "stm32f4xx_hal.h"
#include "math.h"
#include <stdio.h>

#define MPU6050_WHO_AM_I_REG   0x75
#define MPU6050_PWR_MGMT_1_REG 0x6B

volatile uint32_t IMU_reinit_count = 0;

#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

/* Raw tilt (atan2(accZ, accX)) reading at the robot's upright balance point,
   subtracted off so upright reads 0. Measured ~-0.206 rad (accX~=10.05,
   accZ~=-2.1 at upright). Trim if upright does not read exactly zero.
   2026-12-22: IMU re-mounted rigidly (glued; it could flex ~7 deg on its header
   pins). Stationary test (DIAG_TEST 1) with the chassis verified vertical read
   theta = +0.0269 rad (std 0.0009) with the old -0.206 (repeat after re-placing: +0.0272), so the offset becomes
   -0.206 + 0.0269 = -0.1791. Re-check if the IMU is ever disturbed.
   2026-12-23: the battery (held by friction, adjustable by a few mm) was removed
   and refitted, which moved the balance point: mean theta while balancing was
   +0.049 rad (logs/2026-12-23_1439_..._62s.txt; the integral of phi sat at its
   clamp). Trimmed to the BALANCE point, not the vertical chassis:
   -0.1791 + 0.0490 = -0.1301. Re-trim (mean theta of a balance log) whenever the
   battery is reseated, unless its position is made repeatable. */
#define IMU_THETA_OFFSET (-0.1301)

/* Variable declarations */
TM_MPU6050_t IMU_datastruct;

TM_MPU6050_Result_t status;

/* I2C3 bus recovery (SCL = PA8, SDA = PC9). If a reset/brownout left the
 * MPU6050 holding SDA low mid-transfer, the master can never issue a START and
 * HAL_I2C blocks forever (worse at boot, before the RTOS tick runs, so the
 * HAL timeout never advances -> dead board). Bit-bang up to 9 SCL pulses to
 * flush the slave, send a STOP, then force-reset the I2C peripheral so its
 * BUSY flag clears. Safe when the bus is already idle (does nothing harmful). */
static void IMU_i2c_bus_recovery(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_OUTPUT_OD;   /* open-drain, like a real I2C line */
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = GPIO_PIN_8; HAL_GPIO_Init(GPIOA, &g);   /* SCL */
    g.Pin = GPIO_PIN_9; HAL_GPIO_Init(GPIOC, &g);   /* SDA */

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);

    /* Clock out until the slave releases SDA (or 9 tries). */
    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9) == GPIO_PIN_RESET; i++)
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 1000; d++) { __asm volatile("nop"); }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile int d = 0; d < 1000; d++) { __asm volatile("nop"); }
    }

    /* STOP: SDA low -> high while SCL high. */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 1000; d++) { __asm volatile("nop"); }
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile int d = 0; d < 1000; d++) { __asm volatile("nop"); }

    /* Clear the peripheral's latched BUSY state. */
    __HAL_RCC_I2C3_FORCE_RESET();
    for (volatile int d = 0; d < 1000; d++) { __asm volatile("nop"); }
    __HAL_RCC_I2C3_RELEASE_RESET();
}

/* Function defintions */
/* Returns 0 if the IMU answered and was configured, else the TM_MPU6050 error code.
   Call it from a thread (after osKernelStart): the HAL tick only advances in the
   FreeRTOS SysTick, so before the scheduler runs the I2C timeouts never expire and
   a missed ACK hangs forever (seen 2026-12-23 after flashing). */
int IMU_init(void)
{
    /* Clear any latched I2C bus before talking to the IMU (recovers from a
       fall/brownout or a reset mid-transfer that left SDA stuck low). */
    IMU_i2c_bus_recovery();

    /* Initialise IMU with AD0 LOW, accelleration sensitivity +-4g, gyroscope +-250 deg/s */
    return (int)TM_MPU6050_Init(&IMU_datastruct, TM_MPU6050_Device_0, TM_MPU6050_Accelerometer_4G, TM_MPU6050_Gyroscope_250s);
}

void IMU_read(void)
{
    /* Read all IMU values */
    TM_MPU6050_ReadAll(&IMU_datastruct);
}

float get_gyroX(void)
{
    /* Convert accelleration reading to ms^-2 */
    int16_t gyroX_raw = IMU_datastruct.Gyroscope_X;

    // scale = size of data type/(g * acceleration range)
    float gyroX = (float)gyroX_raw / 7.5096e+03f;
    /* return the Y acceleration */
    return gyroX;
}

float get_gyroY(void)
{
    /* Convert accelleration reading to ms^-2 */
    int16_t gyroY_raw = IMU_datastruct.Gyroscope_Y;

    // scale = size of data type/(g * acceleration range)
    float gyroY = (float)gyroY_raw / 7.5096e+03f;
    /* return the Y acceleration */
    return gyroY;
}

float get_gyroZ(void)
{
    /* Convert accelleration reading to ms^-2 */
    int16_t gyroZ_raw = IMU_datastruct.Gyroscope_Z;

    // scale = size of data type/(g * acceleration range)
    float gyroZ = (float)gyroZ_raw / 7.5096e+03f;
    /* return the Y acceleration */
    return gyroZ;
}

float get_accX(void)
{
    /* Convert accelleration reading to ms^-2 */
    int16_t accX_raw = IMU_datastruct.Accelerometer_X;

    // scale = size of data type/(g * acceleration range)
    float accX = (float)accX_raw / 835.0408f;
    /* return the Y acceleration */
    return accX;
}

float get_accY(void)
{
    /* Convert accelleration reading to ms^-2 */
    int16_t accY_raw = IMU_datastruct.Accelerometer_Y;

    // scale = size of data type/(g * acceleration range)
    float accY = (float)accY_raw / 835.0408f;
    /* return the Y acceleration */
    return accY;
}

float get_accZ(void)
{
    /* Convert accelleration reading to ms^-2 */
    int16_t accZ_raw = IMU_datastruct.Accelerometer_Z;

    // scale = size of data type/(g * acceleration range)
    float accZ = (float)accZ_raw / 835.0408f;
    /* return the Y acceleration */
    return accZ;
}

double get_acc_angleX(void)
{
    /* compute IMU angle using accY and accZ using atan2 */
    double Theta_X = atan2(get_accZ(), get_accY());
    /* return the IMU angle */
    return Theta_X;
}

double get_acc_angleY(void)
{
    /* Tilt about Y from the gravity vector in the X-Z plane. Uses
       atan2(accZ, accX): at upright gravity is ~along +X so this is small, and
       its time-derivative matches +gyroY (verified from logged motion), which
       the steady-state Kalman filter needs for consistent accel/gyro fusion.
       (atan2(accX, accZ) gave the opposite sign and broke the fusion.) */
    double Theta_Y = atan2(get_accZ(), get_accX());
    /* return the IMU angle, zeroed at upright */
    return Theta_Y - IMU_THETA_OFFSET;
}

double get_acc_angleZ(void)
{
    /* compute IMU angle using accY and accZ using atan2 */
    double Theta_Z = atan2(get_accY(), get_accX());
    /* return the IMU angle */
    return Theta_Z;
}

uint8_t IMU_whoami(void)
{
    uint8_t v = 0;
    TM_I2C_Read(MPU6050_I2C, IMU_datastruct.Address, MPU6050_WHO_AM_I_REG, &v);
    return v;
}

uint8_t IMU_connected(void)
{
    return (TM_I2C_IsDeviceConnected(MPU6050_I2C, IMU_datastruct.Address) == TM_I2C_Result_Ok) ? 1 : 0;
}

/* Keep the MPU6050 alive: if it has reset to sleep (e.g. a motor-current
   brownout) or stopped answering, PWR_MGMT_1 will not read back 0x00 -- then
   re-initialise it (re-wake + reconfigure ranges/DLPF) so data resumes. Call
   periodically from the control loop. */
void IMU_keepalive(void)
{
    uint8_t pwr = 0xFF;
    TM_I2C_Result_t r = TM_I2C_Read(MPU6050_I2C, IMU_datastruct.Address, MPU6050_PWR_MGMT_1_REG, &pwr);
    if (r != TM_I2C_Result_Ok || pwr != 0x00)
    {
        IMU_i2c_bus_recovery();   /* unstick the bus before re-init */
        TM_MPU6050_Init(&IMU_datastruct, TM_MPU6050_Device_0,
                        TM_MPU6050_Accelerometer_4G, TM_MPU6050_Gyroscope_250s);
        IMU_reinit_count++;
    }
}

/* One-shot diagnostic: probe every 7-bit I2C address on the MPU6050 bus and
   report which ones ACK. Run from a thread (not the timer callback); it can
   take ~1 s because unanswered addresses time out. */
void IMU_bus_scan(void)
{
    uint8_t found = 0;
    printf("I2C scan (bus=I2C1, PB6/PB7)...\n");
    for (uint8_t a = 1; a < 128; a++)
    {
        if (TM_I2C_IsDeviceConnected(MPU6050_I2C, (uint8_t)(a << 1)) == TM_I2C_Result_Ok)
        {
            printf("  ACK at 7-bit 0x%02X (8-bit 0x%02X)\n", a, (uint8_t)(a << 1));
            found++;
        }
    }
    printf("I2C scan done: %u device(s) found\n", found);
}