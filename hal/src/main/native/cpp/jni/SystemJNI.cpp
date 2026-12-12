// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <jni.h>

#include "HALUtil.hpp"
#include "org_wpilib_hardware_hal_SystemJNI.h"
#include "wpi/hal/System.h"

using namespace wpi::hal;

extern "C" {

/*
 * Class:     org_wpilib_hardware_hal_SystemJNI
 * Method:    getCPUTemp
 * Signature: ()D
 */
JNIEXPORT jdouble JNICALL
Java_org_wpilib_hardware_hal_SystemJNI_getCPUTemp
  (JNIEnv* env, jclass)
{
  int32_t status = 0;
  double val = HAL_GetCPUTemp(&status);
  CheckStatus(env, status);
  return val;
}

/*
 * Class:     org_wpilib_hardware_hal_SystemJNI
 * Method:    getCPUUtilization
 * Signature: ()D
 */
JNIEXPORT jdouble JNICALL
Java_org_wpilib_hardware_hal_SystemJNI_getCPUUtilization
  (JNIEnv* env, jclass)
{
  HAL_Status status = 0;
  double val = HAL_GetCPUUtilization(&status);
  CheckStatus(env, status);
  return val;
}

/*
 * Class:     org_wpilib_hardware_hal_SystemJNI
 * Method:    getRamAvailable
 * Signature: ()J
 */
JNIEXPORT jlong JNICALL
Java_org_wpilib_hardware_hal_SystemJNI_getRamAvailable
  (JNIEnv* env, jclass)
{
  HAL_Status status = 0;
  int64_t val = HAL_GetRamAvailable(&status);
  CheckStatus(env, status);
  return val;
}

/*
 * Class:     org_wpilib_hardware_hal_SystemJNI
 * Method:    getRootStorageAvailable
 * Signature: ()J
 */
JNIEXPORT jlong JNICALL
Java_org_wpilib_hardware_hal_SystemJNI_getRootStorageAvailable
  (JNIEnv* env, jclass)
{
  HAL_Status status = 0;
  int64_t val = HAL_GetRootStorageAvailable(&status);
  CheckStatus(env, status);
  return val;
}

}  // extern "C"
