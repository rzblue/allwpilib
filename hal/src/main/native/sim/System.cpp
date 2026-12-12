// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "wpi/hal/System.h"

#include "mockdata/SystemcoreDataInternal.hpp"
#include "wpi/hal/Errors.h"

using namespace wpi::hal;

namespace wpi::hal::init {
void InitializeSystem() {}
}  // namespace wpi::hal::init

extern "C" {

double HAL_GetCPUTemp(int32_t* status) {
  *status = HAL_SUCCESS;
  return SimSystemcoreData->cpuTemp;
}

double HAL_GetCPUUtilization(HAL_Status* status) {
  *status = HAL_SUCCESS;
  return SimSystemcoreData->cpuUtilization;
}

int64_t HAL_GetRamAvailable(HAL_Status* status) {
  *status = HAL_SUCCESS;
  return SimSystemcoreData->ramAvailable;
}

int64_t HAL_GetRootStorageAvailable(HAL_Status* status) {
  *status = HAL_SUCCESS;
  return SimSystemcoreData->rootStorageAvailable;
}

}  // extern "C"
