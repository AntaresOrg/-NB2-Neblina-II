/**
 * @file       mpu6050.c
 * @brief      MPU6050 accelerometer and gyroscope acquisition over I2C.
 *
 * @organization Antares Foguetemodelismo
 * @year         2026
 * 
 * @type       Source
 * @author     joaoianeczek joaoianeczek@gmail.com
 *
 * @details
 * This source file implements the MPU6050 inertial sensor driver for acceleration and gyroscope acquisition.
 * The driver configures each sensor and converts signed register values to SI units.
 */
#include "avionics/mpu6050.h"

#include <math.h>
#include <stddef.h>

#include "configs/launch_settings.h"
#include "utils/i2c.h"
#include "utils/logs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LOG_TAG "MPU6050"

// Registradores
#define REG_WHO_AM_I      0x75
#define REG_PWR_MGMT_1    0x6B
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_ACCEL_YOUT_H  0x3D
#define REG_ACCEL_ZOUT_H  0x3F
#define REG_GYRO_XOUT_H   0x43
#define REG_GYRO_YOUT_H   0x45
#define REG_GYRO_ZOUT_H   0x47

#define MPU6050_WHO_AM_I_VAL      0x68  // identidade do chip, independe do AD0

// ±16 g -> 2048 LSB/g ; ±1000 °/s -> 32.8 LSB/(°/s)
#define ACCEL_SCALE (9.80665f / 2048.0f)          // m/s^2 por LSB
#define GYRO_SCALE  (0.017453292f / 32.8f)        // rad/s por LSB

static const struct { uint8_t reg, val; } init_seq[] = {
    { REG_PWR_MGMT_1,   0x01 },  // acorda, clock = PLL do giro X
    { REG_CONFIG,       0x03 },  // filtro ~44 Hz
    { REG_ACCEL_CONFIG, 0x18 },  // ±16 g
    { REG_GYRO_CONFIG,  0x10 },  // ±1000 °/s
};

struct mpu6050 {
    uint8_t addr;
    const char *name;
    bool initialized;
};

static mpu6050_t mpu1 = {
    .addr = MPU6050_ADDR_1,
    .name = "MPU1",
    .initialized = false,
};

static mpu6050_t mpu2 = {
    .addr = MPU6050_ADDR_2,
    .name = "MPU2",
    .initialized = false,
};

mpu6050_t *mpu6050_get_device(uint8_t address) {
    switch (address) {
        case MPU6050_ADDR_1: return &mpu1;
        case MPU6050_ADDR_2: return &mpu2;
        default: return NULL;
    }
}

void mpu6050_init(mpu6050_t *mpu) {
    if (mpu == NULL) {
        LOGE(LOG_TAG, "Cannot initialize MPU6050: null device pointer");
        return;
    }
    mpu->initialized = false;
    if (!i2c_is_initialized() && !initialize_i2c()) {
        return;
    }

    uint8_t who_am_i = 0;
    if (read_register(I2C_MASTER_NUM, mpu->addr, REG_WHO_AM_I, &who_am_i, 1) != ESP_OK) {
        LOGE(LOG_TAG, "%s initialization failed while reading WHO_AM_I", mpu->name);
        return;
    }

    if (who_am_i != MPU6050_WHO_AM_I_VAL) {
        LOGE(LOG_TAG, "%s unexpected WHO_AM_I: got 0x%02X, expected 0x%02X",
             mpu->name, who_am_i, MPU6050_WHO_AM_I_VAL);
        return;
    }

    for (size_t i = 0; i < sizeof(init_seq) / sizeof(init_seq[0]); ++i) {
        if (write_register(I2C_MASTER_NUM, mpu->addr, init_seq[i].reg, init_seq[i].val) != ESP_OK) {
            LOGE(LOG_TAG, "%s initialization failed while configuring register 0x%02X",
                 mpu->name, init_seq[i].reg);
            return;
        }
    }

    // Allow the gyroscope to settle after waking from sleep.
    vTaskDelay(pdMS_TO_TICKS(50) + 1);
    mpu->initialized = true;
    LOGI(LOG_TAG, "%s initialized", mpu->name);
}

bool mpu6050_is_initialized(const mpu6050_t *mpu) {
    return mpu && mpu->initialized;
}

static float read_axis(mpu6050_t *mpu, uint8_t reg, float scale) {
    if (mpu == NULL) {
        LOGE(LOG_TAG, "Cannot read register 0x%02X: null device pointer", reg);
        return NAN;
    }
    if (!mpu->initialized) {
        LOGW(LOG_TAG, "%s skipping read of register 0x%02X: sensor not initialized",
             mpu->name, reg);
        return NAN;
    }

    uint8_t bytes[2];
    if (read_register(I2C_MASTER_NUM, mpu->addr, reg, bytes, sizeof(bytes)) != ESP_OK) {
        return NAN;
    }

    // The device returns the most significant byte first.
    int16_t raw = (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
    return raw * scale;
}

float mpu6050_get_acceleration_x(mpu6050_t *mpu) {
    return read_axis(mpu, REG_ACCEL_XOUT_H, ACCEL_SCALE);
}

float mpu6050_get_acceleration_y(mpu6050_t *mpu) {
    return read_axis(mpu, REG_ACCEL_YOUT_H, ACCEL_SCALE);
}

float mpu6050_get_acceleration_z(mpu6050_t *mpu) {
    return read_axis(mpu, REG_ACCEL_ZOUT_H, ACCEL_SCALE);
}

float mpu6050_get_angular_velocity_x(mpu6050_t *mpu) {
    return read_axis(mpu, REG_GYRO_XOUT_H, GYRO_SCALE);
}

float mpu6050_get_angular_velocity_y(mpu6050_t *mpu) {
    return read_axis(mpu, REG_GYRO_YOUT_H, GYRO_SCALE);
}

float mpu6050_get_angular_velocity_z(mpu6050_t *mpu) {
    return read_axis(mpu, REG_GYRO_ZOUT_H, GYRO_SCALE);
}
