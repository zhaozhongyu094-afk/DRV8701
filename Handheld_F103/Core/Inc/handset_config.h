#ifndef HANDSET_CONFIG_H
#define HANDSET_CONFIG_H

#include "../../../Shared/project_config.h"

/* Preset values are used only when no saved parameter record can be loaded.
 * Usable immediately, they are never marked as user calibrated.
 * ADC axis 0/1 refer to the two entries in the existing DMA scan order.
 */
#ifndef HANDSET_AXIS0_MIN_ADC
#define HANDSET_AXIS0_MIN_ADC       0U
#endif
#ifndef HANDSET_AXIS0_CENTER_ADC
#define HANDSET_AXIS0_CENTER_ADC    2000U
#endif
#ifndef HANDSET_AXIS0_MAX_ADC
#define HANDSET_AXIS0_MAX_ADC       4095U
#endif
#ifndef HANDSET_AXIS1_MIN_ADC
#define HANDSET_AXIS1_MIN_ADC       0U
#endif
#ifndef HANDSET_AXIS1_CENTER_ADC
#define HANDSET_AXIS1_CENTER_ADC    2050U
#endif
#ifndef HANDSET_AXIS1_MAX_ADC
#define HANDSET_AXIS1_MAX_ADC       4095U
#endif
/* Retain the original PA3 neutral range 1851..2150 and PA5 range 1951..2150.
 * Per-axis normalized deadbands account for their different resting centers.
 * An explicitly supplied legacy HANDSET_DEFAULT_DEADBAND overrides both axes. */
#ifndef HANDSET_AXIS0_DEADBAND
#ifdef HANDSET_DEFAULT_DEADBAND
#define HANDSET_AXIS0_DEADBAND      HANDSET_DEFAULT_DEADBAND
#else
#define HANDSET_AXIS0_DEADBAND      75U /* normalized permille */
#endif
#endif
#ifndef HANDSET_AXIS1_DEADBAND
#ifdef HANDSET_DEFAULT_DEADBAND
#define HANDSET_AXIS1_DEADBAND      HANDSET_DEFAULT_DEADBAND
#else
#define HANDSET_AXIS1_DEADBAND      50U /* normalized permille */
#endif
#endif
#ifndef HANDSET_THROTTLE_AXIS
#define HANDSET_THROTTLE_AXIS       1U
#endif
#ifndef HANDSET_STEERING_AXIS
#define HANDSET_STEERING_AXIS       0U
#endif
#ifndef HANDSET_THROTTLE_SIGN
#define HANDSET_THROTTLE_SIGN       1
#endif
#ifndef HANDSET_STEERING_SIGN
#define HANDSET_STEERING_SIGN       1
#endif

#define HANDSET_STEER_GAIN_MIN       20
#define HANDSET_STEER_GAIN_MAX       100
#define HANDSET_STEER_GAIN_STEP      5
#ifndef HANDSET_DEFAULT_STEER_GAIN
#define HANDSET_DEFAULT_STEER_GAIN   60  /* percent of full-lock steering command */
#endif
#if HANDSET_DEFAULT_STEER_GAIN < HANDSET_STEER_GAIN_MIN || HANDSET_DEFAULT_STEER_GAIN > HANDSET_STEER_GAIN_MAX || HANDSET_DEFAULT_STEER_GAIN % HANDSET_STEER_GAIN_STEP
#error Invalid default steering gain
#endif

#endif
