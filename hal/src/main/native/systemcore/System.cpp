// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "wpi/hal/System.h"

#include <cstring>

#include "HALInitializer.hpp"
#include "MRCLib_Pending.h"
#include "mrclib/Systemcore.h"
#include "wpi/hal/Errors.h"
using namespace wpi::hal;

namespace wpi::hal::init {
void InitializeSystem() {}
}  // namespace wpi::hal::init

namespace {
constexpr int32_t SYSTEMCORE_IO_FREQUENCY = 500;  // Hz
constexpr int32_t SYSTEMCORE_IO_MS_PER_CYCLE = 1000 / SYSTEMCORE_IO_FREQUENCY;
static_assert(SYSTEMCORE_IO_FREQUENCY * SYSTEMCORE_IO_MS_PER_CYCLE == 1000,
              "SYSTEMCORE_IO_MS_PER_CYCLE lost precision");

constexpr int32_t IoCyclesToMs(int32_t cycles) {
  return cycles / SYSTEMCORE_IO_MS_PER_CYCLE;
}
}  // namespace

extern "C" {

double HAL_GetCPUTemp(int32_t* status) {
  wpi::hal::init::CheckInit();
  double temperature = 0;
  MRC_Status mrcStatus = MRC_Systemcore_GetCPUTemp(&temperature);
  // Return without an error while waiting for the first reading.
  if (mrcStatus != MRC_STATUS_SUCCESS && mrcStatus != MRC_STATUS_NO_VALUE) {
    *status = HAL_INCOMPATIBLE_STATE;
    return 0;
  }
  *status = HAL_SUCCESS;
  return temperature;
}

double HAL_GetCPUUtilization(HAL_Status* status) {
  wpi::hal::init::CheckInit();
  double utilization = 0;
  MRC_Status mrcStatus = MRC_Systemcore_GetCPUUtilization(&utilization);
  // Return without an error while waiting for the first reading.
  if (mrcStatus != MRC_STATUS_SUCCESS && mrcStatus != MRC_STATUS_NO_VALUE) {
    *status = HAL_INCOMPATIBLE_STATE;
    return 0;
  }
  *status = HAL_SUCCESS;
  return utilization;
}

int64_t HAL_GetRamAvailable(HAL_Status* status) {
  wpi::hal::init::CheckInit();
  int64_t bytes = 0;
  MRC_Status mrcStatus = MRC_Systemcore_GetRAMAvailable(&bytes);
  // Return without an error while waiting for the first reading.
  if (mrcStatus != MRC_STATUS_SUCCESS && mrcStatus != MRC_STATUS_NO_VALUE) {
    *status = HAL_INCOMPATIBLE_STATE;
    return 0;
  }
  *status = HAL_SUCCESS;
  return bytes;
}

int64_t HAL_GetRootStorageAvailable(HAL_Status* status) {
  wpi::hal::init::CheckInit();
  int64_t bytes = 0;
  MRC_Status mrcStatus = MRC_Systemcore_GetStorageAvailable(&bytes);
  // Return without an error while waiting for the first reading.
  if (mrcStatus != MRC_STATUS_SUCCESS && mrcStatus != MRC_STATUS_NO_VALUE) {
    *status = HAL_INCOMPATIBLE_STATE;
    return 0;
  }
  *status = HAL_SUCCESS;
  return bytes;
}

void HAL_GetSystemFaults(struct HAL_SystemFaults* faults, HAL_Status* status) {
  wpi::hal::init::CheckInit();
  if (!faults) {
    *status = HAL_NULL_PARAMETER;
    return;
  }

  MRC_IOFaults mrcFaults;
  MRC_Status mrcStatus = MRC_Systemcore_GetIOFaults(&mrcFaults);
  if (mrcStatus != MRC_STATUS_SUCCESS) {
    memset(faults, 0, sizeof(*faults));
    *status = HAL_INCOMPATIBLE_STATE;
    return;
  }

  faults->brownout = mrcFaults.brownout;
  faults->io = mrcFaults.io;
  faults->rsl = mrcFaults.rsl;
  faults->usb = mrcFaults.usb;
  faults->display = mrcFaults.display;
  faults->imu = mrcFaults.imu;
  faults->brownoutActiveTime = IoCyclesToMs(mrcFaults.brownoutCount);
  faults->ioActiveTime = IoCyclesToMs(mrcFaults.ioCount);
  faults->rslActiveTime = IoCyclesToMs(mrcFaults.rslCount);
  faults->usbActiveTime = IoCyclesToMs(mrcFaults.usbCount);
  faults->displayActiveTime = IoCyclesToMs(mrcFaults.displayCount);
  faults->imuActiveTime = IoCyclesToMs(mrcFaults.imuCount);

  *status = HAL_SUCCESS;
}
}  // extern "C"
