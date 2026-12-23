#ifndef IMU_H
#define IMU_H
#include <stdint.h>
/* Add function prototypes here */
int IMU_init(void);   /* 0 = ok; call from a thread (needs the HAL tick) */
void IMU_read(void);
float get_gyroX(void);
float get_gyroY(void);
float get_gyroZ(void);
float get_accX(void);
float get_accY(void);
float get_accZ(void);
double get_acc_angleX(void);
double get_acc_angleY(void);
double get_acc_angleZ(void);

/* Diagnostics: live I2C sanity checks on the MPU6050. */
uint8_t IMU_whoami(void);      /* should read 0x68 if the device answers */
uint8_t IMU_connected(void);   /* 1 if the device ACKs on the bus, else 0 */
void    IMU_bus_scan(void);    /* probe all I2C addresses, print those that ACK */
void    IMU_keepalive(void);   /* re-init the IMU if it has reset/slept */

#endif