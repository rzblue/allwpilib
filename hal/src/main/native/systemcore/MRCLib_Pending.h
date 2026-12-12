// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "mrclib/MrcLibTypes.h"
#include "mrclib/MrcString.h"

/**
 * Fault state of the Systemcore subsystems, as published by the system server.
 *
 * Each flag is nonzero while that subsystem reports a fault. Each count is the
 * number of times the system server has recorded that fault.
 */
struct MRC_IOFaults {
  MRC_Bool brownout;
  MRC_Bool io;
  MRC_Bool rsl;
  MRC_Bool usb;
  MRC_Bool display;
  MRC_Bool imu;
  int32_t brownoutCount;
  int32_t ioCount;
  int32_t rslCount;
  int32_t usbCount;
  int32_t displayCount;
  int32_t imuCount;
};

extern "C" {
/**
 * Gets the current CPU utilization of the robot.
 *
 * If no utilization has been published, stores zero and returns
 * MRC_STATUS_NO_VALUE.
 *
 * @param utilization pointer to store the CPU utilization as a percentage
 *                    (0-100)
 * @return MRC_STATUS_SUCCESS if a reading is available,
 *         MRC_STATUS_NO_VALUE if no reading has been published, or
 *         MRC_STATUS_INVALID_PARAMETER if utilization is null
 */
MRC_Status MRC_CALLCONV MRC_Systemcore_GetCPUUtilization(double* utilization);

/**
 * Gets the amount of RAM currently available on the robot.
 *
 * If no value has been published, stores zero and returns
 * MRC_STATUS_NO_VALUE.
 *
 * @param bytes pointer to store the available RAM in bytes
 * @return MRC_STATUS_SUCCESS if a reading is available,
 *         MRC_STATUS_NO_VALUE if no reading has been published, or
 *         MRC_STATUS_INVALID_PARAMETER if bytes is null
 */
MRC_Status MRC_CALLCONV MRC_Systemcore_GetRAMAvailable(int64_t* bytes);

/**
 * Gets the amount of storage currently available on the robot.
 *
 * If no value has been published, stores zero and returns
 * MRC_STATUS_NO_VALUE.
 *
 * @param bytes pointer to store the available storage in bytes
 * @return MRC_STATUS_SUCCESS if a reading is available,
 *         MRC_STATUS_NO_VALUE if no reading has been published, or
 *         MRC_STATUS_INVALID_PARAMETER if bytes is null
 */
MRC_Status MRC_CALLCONV MRC_Systemcore_GetStorageAvailable(int64_t* bytes);

/**
 * Gets the current fault state of the Systemcore subsystems.
 *
 * If no fault state has been published, zeroes every field and returns
 * MRC_STATUS_NO_VALUE.
 *
 * @param faults pointer to store the fault flags and counts
 * @return MRC_STATUS_SUCCESS if a reading is available,
 *         MRC_STATUS_NO_VALUE if no reading has been published, or
 *         MRC_STATUS_INVALID_PARAMETER if faults is null
 */
MRC_Status MRC_CALLCONV MRC_Systemcore_GetIOFaults(struct MRC_IOFaults* faults);

/**
 * Gets the current utilization of the CAN buses.
 *
 * numValues is an in/out parameter. On entry, it is the capacity of the
 * utilizations array. On return, it is the number of values written. At most
 * MRC_SYSTEMCORE_CAN_BUS_COUNT values are written. If no valid utilization
 * data has been published, the returned utilizations are zero.
 *
 * @param utilizations array to store the CAN bus utilization percentages
 * @param numValues input array capacity and output number of values written
 * @return status of the operation
 */
MRC_Status MRC_CALLCONV
MRC_Systemcore_GetCanBusUtilizations(float* utilizations, size_t* numValues);
}  // extern "C"
