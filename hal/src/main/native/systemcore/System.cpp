// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "wpi/hal/System.h"

#include "HALInitializer.hpp"
#include "mrclib/Systemcore.h"
#include "wpi/hal/Errors.h"

using namespace wpi::hal;

namespace wpi::hal::init {
void InitializeSystem() {}
}  // namespace wpi::hal::init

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
  // TODO: HAL_SYSTEMCORE_SUPPORT
  wpi::hal::init::CheckInit();
  *status = HAL_HANDLE_ERROR;
  return 0;
}

int64_t HAL_GetRamAvailable(HAL_Status* status) {
  // TODO: HAL_SYSTEMCORE_SUPPORT
  wpi::hal::init::CheckInit();
  *status = HAL_HANDLE_ERROR;
  return 0;
}

int64_t HAL_GetRootStorageAvailable(HAL_Status* status) {
  // TODO: HAL_SYSTEMCORE_SUPPORT
  wpi::hal::init::CheckInit();
  *status = HAL_HANDLE_ERROR;
  return 0;
}

}  // extern "C"
