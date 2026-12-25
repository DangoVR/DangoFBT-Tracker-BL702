#ifndef QMI8658_h
#define QMI8658_h

#include "sensor/sensor.h"

/* QST QMI8658A/QMI8658C 6-axis IMU (I2C 0x6A/0x6B, WHO_AM_I 0x00 = 0x05) */
#define QMI8658_WHO_AM_I 0x00
#define QMI8658_REVISION_ID 0x01
#define QMI8658_CTRL1 0x02
#define QMI8658_CTRL2 0x03
#define QMI8658_CTRL3 0x04
#define QMI8658_CTRL5 0x06
#define QMI8658_CTRL7 0x08
#define QMI8658_CTRL8 0x09
#define QMI8658_CTRL9 0x0A
#define QMI8658_FIFO_WTM_TH 0x13
#define QMI8658_FIFO_CTRL 0x14
#define QMI8658_FIFO_SMPL_CNT 0x15
#define QMI8658_FIFO_STATUS 0x16
#define QMI8658_FIFO_DATA 0x17
#define QMI8658_STATUSINT 0x2D
#define QMI8658_STATUS0 0x2E
#define QMI8658_TEMP_L 0x33
#define QMI8658_AX_L 0x35
#define QMI8658_GX_L 0x3B
#define QMI8658_RESET 0x60
#define QMI8658_RESET_DONE 0x4D

#define QMI8658_CMD_ACK 0x00
#define QMI8658_CMD_RST_FIFO 0x04
#define QMI8658_CMD_REQ_FIFO 0x05

int qmi_init(float clock_rate, float accel_period_s, float gyro_period_s, float *accel_actual_period_s,
             float *gyro_actual_period_s);
void qmi_shutdown(void);
void qmi_update_fs(float accel_range, float gyro_range, float *accel_actual_range, float *gyro_actual_range);
int qmi_update_odr(float accel_period_s, float gyro_period_s, float *accel_actual_period_s,
                   float *gyro_actual_period_s);
uint16_t qmi_fifo_read(uint8_t *data, uint16_t capacity_bytes);
int qmi_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3]);
void qmi_accel_read(float a[3]);
void qmi_gyro_read(float g[3]);
float qmi_temp_read(void);
uint8_t qmi_setup_DRDY(uint16_t threshold);
uint8_t qmi_setup_WOM(void);

extern const sensor_imu_t sensor_imu_qmi8658;

#endif
