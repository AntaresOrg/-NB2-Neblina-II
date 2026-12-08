/**
 * @file       mpu6050.h
 * @brief      Driver for the MPU6050 inertial sensor used to read acceleration and angular velocity.
 *
 * @organization Antares Foguetemodelismo
 * @year         2026
 * 
 * @type       Header
 * @author     joaoianeczek joaoianeczek@gmail.com
 *
 * @details
 * This module controls the MPU6050 inertial measurement unit used to measure acceleration and angular velocity.
 * Readings use the sensor axes and the SI units of the project's telemetry packet.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MPU6050_ADDR_1 0x68  // AD0 low
#define MPU6050_ADDR_2 0x69  // AD0 high

typedef struct mpu6050 mpu6050_t;

// Select a driver-owned instance by 7-bit I2C address. Other addresses return NULL.
mpu6050_t *mpu6050_get_device(uint8_t address);

// Call during startup. Check success with mpu6050_is_initialized().
void mpu6050_init(mpu6050_t *mpu);

bool mpu6050_is_initialized(const mpu6050_t *mpu);

// Each getter reads one axis independently. On failure all getters return NAN.
// Accelerometer output is specific force in m/s^2, including the at-rest 1 g response.
float mpu6050_get_acceleration_x(mpu6050_t *mpu);

float mpu6050_get_acceleration_y(mpu6050_t *mpu);

float mpu6050_get_acceleration_z(mpu6050_t *mpu);

// Angular velocity in rad/s about each sensor axis.
float mpu6050_get_angular_velocity_x(mpu6050_t *mpu);

float mpu6050_get_angular_velocity_y(mpu6050_t *mpu);

float mpu6050_get_angular_velocity_z(mpu6050_t *mpu);
