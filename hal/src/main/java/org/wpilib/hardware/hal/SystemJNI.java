// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.wpilib.hardware.hal;

/**
 * System HAL JNI Functions.
 *
 * @see "wpi/hal/System.h"
 */
public class SystemJNI extends JNIWrapper {
  /**
   * Get the current CPU temperature in degrees Celsius.
   *
   * @return current CPU temperature in degrees Celsius
   * @see "HAL_GetCPUTemp"
   */
  public static native double getCPUTemp();

  /**
   * Get the current CPU utilization of the robot controller.
   *
   * @return current CPU utilization as a percentage (0.0 to 100.0)
   * @see "HAL_GetCPUUtilization"
   */
  public static native double getCPUUtilization();

  /**
   * Get the amount of RAM currently available on the robot controller.
   *
   * @return amount of RAM available in bytes
   * @see "HAL_GetRamAvailable"
   */
  public static native long getRamAvailable();

  /**
   * Get the amount of storage currently available on the robot controller's root filesystem.
   *
   * @return amount of storage available in bytes
   * @see "HAL_GetRootStorageAvailable"
   */
  public static native long getRootStorageAvailable();

  /** Utility class. */
  private SystemJNI() {}
}
