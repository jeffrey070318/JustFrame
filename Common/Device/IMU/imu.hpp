/**
 * @file imu.hpp
 * @brief IMU 模块统一聚合头，包含跨型号样本接口与全部板载/外置 IMU 驱动。
 */

#pragma once

#include "imu_sample.hpp"
#include "bmi088.hpp"
#include "dm_imu.hpp"
#include "hipnuc.hpp"
#include "icm20602.hpp"
#include "jy901s.hpp"
#include "lpms.hpp"
#include "mpu6050.hpp"
#include "wit_imu.hpp"
#include "xr_imu.hpp"
