#ifndef PROJECT_CONFIG_H
#define PROJECT_CONFIG_H

/* Shared by BOTH firmware projects. Rebuild and flash both ends after edits.
 * 1: quick start, use saved/default mappings, no commissioning wizard,
 *    one automatic ARM transaction per handset start (also software/watchdog
 *    resets), after discovery and fresh neutral input. Packet retries keep the
 *    same transaction; they do not grant another automatic-start opportunity.
 * 0: commissioning profile, require wheel/stick calibration and manual ARM.
 * This switch never disables STOP, command expiry, driver faults or watchdogs.
 */
#ifndef APP_SIMPLE_STARTUP
#define APP_SIMPLE_STARTUP                 1U
#endif

/* Optional overrides. Normally only APP_SIMPLE_STARTUP needs changing. */
#ifndef APP_ENABLE_CALIBRATION_WIZARD
#define APP_ENABLE_CALIBRATION_WIZARD      (1U - APP_SIMPLE_STARTUP)
#endif
#ifndef APP_REQUIRE_WHEEL_CALIBRATION
#define APP_REQUIRE_WHEEL_CALIBRATION      (1U - APP_SIMPLE_STARTUP)
#endif
#ifndef APP_REQUIRE_STICK_CALIBRATION
#define APP_REQUIRE_STICK_CALIBRATION      (1U - APP_SIMPLE_STARTUP)
#endif
#ifndef APP_AUTO_ARM_ON_POWERUP
#define APP_AUTO_ARM_ON_POWERUP             APP_SIMPLE_STARTUP
#endif

#if (APP_SIMPLE_STARTUP > 1U) || (APP_ENABLE_CALIBRATION_WIZARD > 1U) || \
    (APP_REQUIRE_WHEEL_CALIBRATION > 1U) || (APP_REQUIRE_STICK_CALIBRATION > 1U) || \
    (APP_AUTO_ARM_ON_POWERUP > 1U)
#error Project switches must be 0 or 1
#endif

#endif
