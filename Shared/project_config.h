#ifndef PROJECT_CONFIG_H
#define PROJECT_CONFIG_H
/* The car accepts both axes as centered within this normalized range. */
#define APP_VEHICLE_JOYSTICK_DEADBAND 40

/* The optional setup pages never gate ordinary operation. Both builds use
 * valid saved settings first, otherwise the board presets. */
#ifndef APP_ENABLE_CALIBRATION_WIZARD
#define APP_ENABLE_CALIBRATION_WIZARD 1U
#endif
#if APP_ENABLE_CALIBRATION_WIZARD > 1U
#error APP_ENABLE_CALIBRATION_WIZARD must be 0 or 1
#endif
#endif
