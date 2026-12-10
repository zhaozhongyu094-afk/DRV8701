#ifndef HANDSET_CONFIG_H
#define HANDSET_CONFIG_H

#include "../../../Shared/project_config.h"

/* Preset values are used only when no saved parameter record can be loaded.
 * They are usable in the simple profile, but never marked as calibrated.
 * ADC axis 0/1 refer to the two entries in the existing DMA scan order.
 */
#ifndef HANDSET_AXIS0_MIN_ADC
#define HANDSET_AXIS0_MIN_ADC       0U
#endif
#ifndef HANDSET_AXIS0_CENTER_ADC
#define HANDSET_AXIS0_CENTER_ADC    2048U
#endif
#ifndef HANDSET_AXIS0_MAX_ADC
#define HANDSET_AXIS0_MAX_ADC       4095U
#endif
#ifndef HANDSET_AXIS1_MIN_ADC
#define HANDSET_AXIS1_MIN_ADC       0U
#endif
#ifndef HANDSET_AXIS1_CENTER_ADC
#define HANDSET_AXIS1_CENTER_ADC    2048U
#endif
#ifndef HANDSET_AXIS1_MAX_ADC
#define HANDSET_AXIS1_MAX_ADC       4095U
#endif
#ifndef HANDSET_DEFAULT_DEADBAND
#define HANDSET_DEFAULT_DEADBAND    40U /* normalized permille */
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

#endif
