// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <stdint.h>

#include "wpi/hal/Types.h"

/**
 * @defgroup hal_system System functions
 * @ingroup hal_capi
 * @{
 */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Get the current CPU temperature in degrees Celsius
 *
 * @param[out] status the error code, or 0 for success
 * @return current CPU temperature in degrees Celsius
 */
double HAL_GetCPUTemp(int32_t* status);

/**
 * Get the current CPU utilization of the robot controller.
 *
 * @param[out] status the error code, or 0 for success
 * @return current CPU utilization as a percentage (0.0 to 100.0)
 */
double HAL_GetCPUUtilization(HAL_Status* status);

/**
 * Get the amount of RAM currently available on the robot controller.
 *
 * @param[out] status the error code, or 0 for success
 * @return amount of RAM available in bytes
 */
int64_t HAL_GetRamAvailable(HAL_Status* status);

/**
 * Get the amount of storage currently available on the robot controller's root
 * filesystem.
 *
 * @param[out] status the error code, or 0 for success
 * @return amount of storage available in bytes
 */
int64_t HAL_GetRootStorageAvailable(HAL_Status* status);

#ifdef __cplusplus
}  // extern "C"
#endif
/** @} */
