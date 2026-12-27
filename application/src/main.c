/*
 * main.c
 *
 *  Created on: 18 apr. 2020
 *      Author: Ludo
 */

// Peripherals.
#include "exti.h"
#include "gpio.h"
#include "i2c_address.h"
#include "iwdg.h"
#include "lptim.h"
#include "mcu_mapping.h"
#include "nvic.h"
#include "nvic_priority.h"
#include "nvm.h"
#include "nvm_address.h"
#include "pwr.h"
#include "rcc.h"
#include "rtc.h"
// Components.
#include "fxls89xxxx.h"
#include "mma865xfc.h"
#include "accelerometer.h"
#include "sensors_hw.h"
#include "sht3x.h"
// Utils.
#include "error.h"
#include "maths.h"
#include "types.h"
// Middleware.
#include "analog.h"
#include "cli.h"
#include "gps.h"
#include "power.h"
#include "sigfox_ep_addon_aw_api.h"
#include "sigfox_ep_api.h"
#include "sigfox_ep_frames.h"
#include "sigfox_types.h"
#include "sigfox_rc.h"
#include "wifi.h"
// Applicative.
#include "error_base.h"
#include "tkfx_flags.h"
#include "version.h"

/*** MAIN macros ***/

// Monitoring period.
#define TKFX_MONITORING_PERIOD_MINUTES_MIN                  30
#define TKFX_MONITORING_PERIOD_MINUTES_DEFAULT              (1 * MATH_MINUTES_PER_HOUR)
#define TKFX_MONITORING_PERIOD_MINUTES_MAX                  (4 * MATH_MINUTES_PER_HOUR)
// Downlink period.
#define TKFX_CONFIGURATION_PERIOD_SECONDS                   (25 * MATH_SECONDS_PER_HOUR)
// Error stack.
#define TKFX_ERROR_STACK_BLANKING_TIME_SECONDS              (1 * MATH_SECONDS_PER_DAY)
// Charge latching.
#define TKFX_CHARGE_TOGGLE_PERIOD_SECONDS                   (10 * MATH_SECONDS_PER_MINUTE)
// Sigfox TX output power range.
#define TKFX_SIGFOX_TX_POWER_DBM_EIRP_MIN                   14
#define TKFX_SIGFOX_TX_POWER_DBM_EIRP_MAX                   22
// WiFi scan.
#define TKFX_WIFI_SCAN_ACCESS_POINT_LIST_SIZE               10
#define TKFX_WIFI_SCAN_TIMEOUT_SECONDS                      30
// Start detection.
#define TKFX_START_DETECTION_WINDOWS_MIN                    1
#define TKFX_START_DETECTION_WINDOWS_DEFAULT                4
#define TKFX_START_DETECTION_WINDOWS_MAX                    30
#define TKFX_START_DETECTION_THRESHOLD_IRQ_MIN              1
#define TKFX_START_DETECTION_THRESHOLD_IRQ_DEFAULT          5
#define TKFX_START_DETECTION_THRESHOLD_IRQ_MAX              50
// Stop detection.
#define TKFX_STOP_DETECTION_THRESHOLD_MINUTES_MIN           1
#define TKFX_STOP_DETECTION_THRESHOLD_MINUTES_DEFAULT       5
#define TKFX_STOP_DETECTION_THRESHOLD_MINUTES_MAX           (4 * MATH_MINUTES_PER_HOUR)
// Geolocation periods.
#define TKFX_GEOLOC_PERIOD_MOVING_MINUTES_MIN               5
#define TKFX_GEOLOC_PERIOD_MOVING_MINUTES_DEFAULT           5
#define TKFX_GEOLOC_PERIOD_MOVING_MINUTES_MAX               (4 * MATH_MINUTES_PER_HOUR)
#define TKFX_GEOLOC_PERIOD_STOPPED_HOURS_MIN                1
#define TKFX_GEOLOC_PERIOD_STOPPED_HOURS_DEFAULT            (1 * MATH_HOURS_PER_DAY)
#define TKFX_GEOLOC_PERIOD_STOPPED_HOURS_MAX                (1 * MATH_HOURS_PER_WEEK)
// Adaptative flags.
#define TKFX_FLAG_MIN                                       0
#define TKFX_FLAG_MAX                                       1
#define TKFX_FLAG_NVM_OFFSET                                0x55
// GPS settings.
#define TKFX_GPS_TIMEOUT_SECONDS_MIN                        30
#define TKFX_GPS_TIMEOUT_SECONDS_DEFAULT                    (3 * MATH_SECONDS_PER_MINUTE)
#define TKFX_GPS_TIMEOUT_SECONDS_MAX                        (3 * MATH_SECONDS_PER_MINUTE)
#define TKFX_GPS_ALTITUDE_STABILITY_FILTER_MIN              0
#define TKFX_GPS_ALTITUDE_STABILITY_FILTER_MOVING_DEFAULT   2
#define TKFX_GPS_ALTITUDE_STABILITY_FILTER_STOPPED_DEFAULT  5
#define TKFX_GPS_ALTITUDE_STABILITY_FILTER_MAX              15
#define TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET       0x55
// Voltage hysteresis for power management.
#ifdef TKFX_MODE_SUPERCAPACITOR
#define TKFX_STORAGE_VOLTAGE_MV_MAX                         2700
#define TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV       1500
#define TKFX_MODE_LOW_POWER_STORAGE_VOLTAGE_THRESHOLD_MV    1000
#endif
#ifdef TKFX_MODE_BATTERY
#define TKFX_STORAGE_VOLTAGE_MV_MAX                         4200
#define TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV       3700
#define TKFX_MODE_LOW_POWER_STORAGE_VOLTAGE_THRESHOLD_MV    3500
#endif
#define TKFX_MODE_SWITCH_HYSTERESIS_MV                      100

/*** MAIN structures ***/

/*******************************************************************/
typedef enum {
    TKFX_STATE_STARTUP = 0,
    TKFX_STATE_MONITORING,
#ifdef SIGFOX_EP_BIDIRECTIONAL
    TKFX_STATE_CONFIGURATION,
#endif
    TKFX_STATE_GEOLOC_GPS,
#ifdef HW2_0
    TKFX_STATE_GEOLOC_WIFI,
#endif
    TKFX_STATE_ERROR_STACK,
    TKFX_STATE_TASK_CHECK,
    TKFX_STATE_SLEEP,
    TKFX_STATE_LAST
} TKFX_state_t;

/*******************************************************************/
typedef enum {
    TKFX_MODE_ACTIVE = 0,   // All features enabled.
    TKFX_MODE_LOW_POWER,    // Tracking disabled and only periodic Sigfox messages.
    TKFX_MODE_OFF,          // No tracking and no radio.
    TKFX_MODE_LAST
} TKFX_mode_t;

/*******************************************************************/
typedef union {
    uint8_t all;
    struct {
        unsigned configuration_updated :1;
        unsigned daily_downlink :1;
        unsigned gps_backup_state :1;
        unsigned accelerometer_state :1;
        unsigned tracker_state :1;
        unsigned lse_status :1;
        unsigned moving_flag :1;
        unsigned alarm_flag :1;
    } __attribute__((scalar_storage_order("big-endian"))) __attribute__((packed));
} TKFX_status_t;

/*******************************************************************/
typedef union {
    uint8_t all;
    struct {
        unsigned error_stack_enable :1;
        unsigned geoloc_request :1;
        unsigned configuration_request :1;
        unsigned monitoring_request :1;
        unsigned reset_request :1;
        unsigned por :1;
    } __attribute__((scalar_storage_order("big-endian"))) __attribute__((packed));
} TKFX_flags_t;

/*!******************************************************************
 * \struct TKFX_tracking_parameters_t
 * \brief Tracking parameters structure.
 *******************************************************************/
typedef struct {
    uint8_t start_detection_windows;
    uint8_t start_detection_threshold_irq;
    uint8_t stop_detection_threshold_minutes;
    uint8_t geoloc_period_moving_minutes;
    uint8_t geoloc_period_stopped_hours;
    uint8_t adaptative_tx_power_flag;
    uint8_t adaptative_ul_bit_rate_flag;
} TKFX_tracking_parameters_t;

/*!******************************************************************
 * \struct TKFX_gps_settings_t
 * \brief GPS settings structure.
 *******************************************************************/
typedef struct {
    uint8_t gps_timeout_seconds;
    uint8_t gps_altitude_stability_filter_moving;
    uint8_t gps_altitude_stability_filter_stopped;
} TKFX_gps_settings_t;

/*!******************************************************************
 * \struct TKFX_configuration_t
 * \brief Tracker configuration structure.
 *******************************************************************/
typedef struct {
    uint8_t monitoring_period_minutes;
    TKFX_tracking_parameters_t tracking_parameters;
    TKFX_gps_settings_t gps_settings;
} TKFX_configuration_t;

#ifndef TKFX_MODE_CLI
/*******************************************************************/
typedef struct {
    // State machine.
    TKFX_state_t state;
    TKFX_status_t status;
    TKFX_mode_t mode;
    volatile TKFX_flags_t flags;
    // Monitoring.
    uint32_t monitoring_last_time_seconds;
    uint16_t temperature_tenth_degrees;
    uint8_t humidity_percent;
    uint16_t source_voltage_ten_mv;
    uint16_t storage_voltage_mv;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    uint32_t configuration_last_time_seconds;
#endif
    // Error stack.
    uint32_t error_stack_last_time_seconds;
    // Tracker algorithm.
    TKFX_configuration_t configuration;
    volatile uint8_t motion_irq_window_index;
    volatile uint8_t motion_irq_count[TKFX_START_DETECTION_WINDOWS_MAX];
    volatile uint32_t motion_irq_last_time_seconds;
    uint32_t geoloc_last_time_seconds;
    GPS_position_t geoloc_position;
#ifdef HW2_0
    uint32_t charge_toggle_last_time;
#endif
} TKFX_context_t;
#endif

/*** MAIN global variables ***/

#ifndef TKFX_MODE_CLI
static TKFX_context_t tkfx_ctx;
#endif

/*** MAIN functions ***/

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_rtc_wakeup_timer_irq_callback(void) {
    // Switch and clear next window.
    tkfx_ctx.motion_irq_window_index = ((tkfx_ctx.motion_irq_window_index + 1) % tkfx_ctx.configuration.tracking_parameters.start_detection_windows);
    tkfx_ctx.motion_irq_count[tkfx_ctx.motion_irq_window_index] = 0;
    // Periodically enable the accelerometer interrupt to check if the device is still moving.
    if ((tkfx_ctx.mode == TKFX_MODE_ACTIVE) && (tkfx_ctx.status.moving_flag != 0)) {
        SENSORS_HW_enable_accelerometer_interrupt();
    }
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_motion_irq_callback(void) {
    // Update variables.
    tkfx_ctx.motion_irq_count[tkfx_ctx.motion_irq_window_index]++;
    tkfx_ctx.motion_irq_last_time_seconds = RTC_get_uptime_seconds();
    // Temporarily disable interrupt while the device is moving to limit MCU wake-up events and save power consumption.
    if ((tkfx_ctx.mode == TKFX_MODE_ACTIVE) && (tkfx_ctx.status.moving_flag != 0)) {
        SENSORS_HW_disable_accelerometer_interrupt();
    }
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_reset_motion_irq_windows(void) {
    // Local variables.
    uint8_t idx = 0;
    // Reset windows.
    for (idx = 0; idx < TKFX_START_DETECTION_WINDOWS_MAX; idx++) {
        tkfx_ctx.motion_irq_count[idx] = 0;
    }
    tkfx_ctx.motion_irq_window_index = 0;
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static uint8_t _TKFX_check_motion_irq_windows(void) {
    // Local variables.
    uint8_t motion_confirmed = 1;
    uint8_t idx = 0;
    // Check if IRQ threshold has been reached on all windows.
    for (idx = 0; idx < tkfx_ctx.configuration.tracking_parameters.start_detection_windows; idx++) {
        if (tkfx_ctx.motion_irq_count[idx] < tkfx_ctx.configuration.tracking_parameters.start_detection_threshold_irq) {
            motion_confirmed = 0;
            break;
        }
    }
    return motion_confirmed;
}
#endif

#if (!(defined TKFX_MODE_CLI) && (defined SIGFOX_EP_BIDIRECTIONAL))
/*******************************************************************/
static void _TKFX_load_monitoring_period(void) {
    // Local variables.
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t nvm_byte = 0;
    // Start detection windows.
    nvm_status = NVM_read(NVM_ADDRESS_MONITORING_PERIOD_MINUTES, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_MONITORING_PERIOD_MINUTES_MIN) || (nvm_byte > TKFX_MONITORING_PERIOD_MINUTES_MAX)) {
        // Reset to default value.
        nvm_byte = TKFX_MONITORING_PERIOD_MINUTES_DEFAULT;
        ERROR_stack_add(ERROR_NVM_MONITORING_PERIOD);
    }
    tkfx_ctx.configuration.monitoring_period_minutes = nvm_byte;
}
#endif

#if (!(defined TKFX_MODE_CLI) && (defined SIGFOX_EP_BIDIRECTIONAL))
/*******************************************************************/
static void _TKFX_store_monitoring_period(uint8_t new_monitoring_period, uint8_t* configuration_status) {
    // Local variables.
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t generic_u8 = 0;
    // Set status to success by default.
    (*configuration_status) = 1;
    // Start detection windows.
    if ((new_monitoring_period >= TKFX_MONITORING_PERIOD_MINUTES_MIN) && (new_monitoring_period <= TKFX_MONITORING_PERIOD_MINUTES_MAX)) {
        // Update context.
        tkfx_ctx.configuration.monitoring_period_minutes = new_monitoring_period;
        // Write new value in NVM.
        generic_u8 = new_monitoring_period;
        nvm_status = NVM_write(NVM_ADDRESS_MONITORING_PERIOD_MINUTES, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_MONITORING_PERIOD);
        (*configuration_status) = 0;
    }
}
#endif

#if (!(defined TKFX_MODE_CLI) && (defined SIGFOX_EP_BIDIRECTIONAL))
/*******************************************************************/
static void _TKFX_load_tracking_parameters(void) {
    // Local variables.
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t nvm_byte = 0;
    // Start detection windows.
    nvm_status = NVM_read(NVM_ADDRESS_START_DETECTION_WINDOWS, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_START_DETECTION_WINDOWS_MIN) || (nvm_byte > TKFX_START_DETECTION_WINDOWS_MAX)) {
        // Reset to default value.
        nvm_byte = TKFX_START_DETECTION_WINDOWS_DEFAULT;
        ERROR_stack_add(ERROR_NVM_START_DETECTION_WINDOWS);
    }
    tkfx_ctx.configuration.tracking_parameters.start_detection_windows = nvm_byte;
    // Start detection threshold.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_START_DETECTION_THRESHOLD_IRQ, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_START_DETECTION_THRESHOLD_IRQ_MIN) || (nvm_byte > TKFX_START_DETECTION_THRESHOLD_IRQ_MAX)) {
        // Reset to default value.
        nvm_byte = TKFX_START_DETECTION_THRESHOLD_IRQ_DEFAULT;
        ERROR_stack_add(ERROR_NVM_START_DETECTION_THRESHOLD);
    }
    tkfx_ctx.configuration.tracking_parameters.start_detection_threshold_irq = nvm_byte;
    // Stop detection threshold.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_STOP_DETECTION_THRESHOLD_MINUTES, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_STOP_DETECTION_THRESHOLD_MINUTES_MIN) || (nvm_byte > TKFX_STOP_DETECTION_THRESHOLD_MINUTES_MAX)) {
        // Reset to default value.
        nvm_byte = TKFX_STOP_DETECTION_THRESHOLD_MINUTES_DEFAULT;
        ERROR_stack_add(ERROR_NVM_STOP_DETECTION_THRESHOLD);
    }
    tkfx_ctx.configuration.tracking_parameters.stop_detection_threshold_minutes = nvm_byte;
    // Moving geolocation period.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_GEOLOC_PERIOD_MOVING_MINUTES, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_GEOLOC_PERIOD_MOVING_MINUTES_MIN) || (nvm_byte > TKFX_GEOLOC_PERIOD_MOVING_MINUTES_MAX)) {
        // Reset to default value.
        nvm_byte = TKFX_GEOLOC_PERIOD_MOVING_MINUTES_DEFAULT;
        ERROR_stack_add(ERROR_NVM_GEOLOC_PERIOD_MOVING);
    }
    tkfx_ctx.configuration.tracking_parameters.geoloc_period_moving_minutes = nvm_byte;
    // Stopped geolocation period.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_GEOLOC_PERIOD_STOPPED_HOURS, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_GEOLOC_PERIOD_STOPPED_HOURS_MIN) || (nvm_byte > TKFX_GEOLOC_PERIOD_STOPPED_HOURS_MAX)) {
       // Reset to default value.
       nvm_byte = TKFX_GEOLOC_PERIOD_STOPPED_HOURS_DEFAULT;
       ERROR_stack_add(ERROR_NVM_GEOLOC_PERIOD_STOPPED);
    }
    tkfx_ctx.configuration.tracking_parameters.geoloc_period_stopped_hours = nvm_byte;
    // Adaptative TX power flag.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_ADAPTATIVE_TX_POWER_FLAG, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < (TKFX_FLAG_NVM_OFFSET + TKFX_FLAG_MIN)) || (nvm_byte > (TKFX_FLAG_NVM_OFFSET + TKFX_FLAG_MAX))) {
       // Reset to default value.
       nvm_byte = (TKFX_FLAG_NVM_OFFSET + TKFX_FLAG_MAX);
       ERROR_stack_add(ERROR_NVM_ADAPTATIVE_TX_POWER_FLAG);
    }
    tkfx_ctx.configuration.tracking_parameters.adaptative_tx_power_flag = (nvm_byte - TKFX_FLAG_NVM_OFFSET);
    // Adaptative UL bit rate flag.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_ADAPTATIVE_UL_BIT_RATE_FLAG, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < (TKFX_FLAG_NVM_OFFSET + TKFX_FLAG_MIN)) || (nvm_byte > (TKFX_FLAG_NVM_OFFSET + TKFX_FLAG_MAX))) {
        // Reset to default value.
        nvm_byte = (TKFX_FLAG_NVM_OFFSET + TKFX_FLAG_MAX);
        ERROR_stack_add(ERROR_NVM_ADAPTATIVE_UL_BIT_RATE_FLAG);
    }
    // Check value.
    tkfx_ctx.configuration.tracking_parameters.adaptative_ul_bit_rate_flag = (nvm_byte - TKFX_FLAG_NVM_OFFSET);
}
#endif

#if (!(defined TKFX_MODE_CLI) && (defined SIGFOX_EP_BIDIRECTIONAL))
/*******************************************************************/
static void _TKFX_store_tracking_parameters(TKFX_tracking_parameters_t* new_tracking_parameters, uint8_t* configuration_status) {
    // Local variables.
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t generic_u8 = 0;
    // Set status to success by default.
    (*configuration_status) = 1;
    // Start detection windows.
    generic_u8 = (new_tracking_parameters->start_detection_windows);
    if ((generic_u8 >= TKFX_START_DETECTION_WINDOWS_MIN) && (generic_u8 <= TKFX_START_DETECTION_WINDOWS_MAX)) {
        // Update context.
        tkfx_ctx.configuration.tracking_parameters.start_detection_windows = generic_u8;
        // Write new value in NVM.
        nvm_status = NVM_write(NVM_ADDRESS_START_DETECTION_WINDOWS, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_START_DETECTION_WINDOWS);
        (*configuration_status) = 0;
    }
    // Start detection threshold.
    generic_u8 = (new_tracking_parameters->start_detection_threshold_irq);
    if ((generic_u8 >= TKFX_START_DETECTION_THRESHOLD_IRQ_MIN) && (generic_u8 <= TKFX_START_DETECTION_THRESHOLD_IRQ_MAX)) {
        // Update context.
        tkfx_ctx.configuration.tracking_parameters.start_detection_threshold_irq  = generic_u8;
        // Write new value in NVM.
        nvm_status = NVM_write(NVM_ADDRESS_START_DETECTION_THRESHOLD_IRQ, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_START_DETECTION_THRESHOLD);
        (*configuration_status) = 0;
    }
    // Stop detection threshold.
    generic_u8 = (new_tracking_parameters->stop_detection_threshold_minutes);
    if ((generic_u8 >= TKFX_STOP_DETECTION_THRESHOLD_MINUTES_MIN) && (generic_u8 <= TKFX_STOP_DETECTION_THRESHOLD_MINUTES_MAX)) {
        // Update context.
        tkfx_ctx.configuration.tracking_parameters.stop_detection_threshold_minutes = generic_u8;
        // Write new value in NVM.
        nvm_status = NVM_write(NVM_ADDRESS_STOP_DETECTION_THRESHOLD_MINUTES, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_STOP_DETECTION_THRESHOLD);
        (*configuration_status) = 0;
    }
    // Moving geolocation period.
    generic_u8 = (new_tracking_parameters->geoloc_period_moving_minutes);
    if ((generic_u8 >= TKFX_GEOLOC_PERIOD_MOVING_MINUTES_MIN) && (generic_u8 <= TKFX_GEOLOC_PERIOD_MOVING_MINUTES_MAX)) {
        // Update context.
        tkfx_ctx.configuration.tracking_parameters.geoloc_period_moving_minutes  = generic_u8;
        // Write new value in NVM.
        nvm_status = NVM_write(NVM_ADDRESS_GEOLOC_PERIOD_MOVING_MINUTES, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_GEOLOC_PERIOD_MOVING);
        (*configuration_status) = 0;
    }
    // Stopped geolocation period.
    generic_u8 = (new_tracking_parameters->geoloc_period_stopped_hours);
    if ((generic_u8 >= TKFX_GEOLOC_PERIOD_STOPPED_HOURS_MIN) && (generic_u8 <= TKFX_GEOLOC_PERIOD_STOPPED_HOURS_MAX)) {
        // Update context.
        tkfx_ctx.configuration.tracking_parameters.geoloc_period_stopped_hours  = generic_u8;
        // Write new value in NVM.
        nvm_status = NVM_write(NVM_ADDRESS_GEOLOC_PERIOD_STOPPED_HOURS, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_GEOLOC_PERIOD_STOPPED);
        (*configuration_status) = 0;
    }
    // Adaptative TX power flag.
    generic_u8 = ((new_tracking_parameters->adaptative_tx_power_flag) == 0) ? 0 : 1;
    // Update context.
    tkfx_ctx.configuration.tracking_parameters.adaptative_tx_power_flag  = generic_u8;
    // Write new value in NVM.
    generic_u8 += TKFX_FLAG_NVM_OFFSET;
    nvm_status = NVM_write(NVM_ADDRESS_ADAPTATIVE_TX_POWER_FLAG, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Adaptative UL bit rate flag.
    generic_u8 = ((new_tracking_parameters->adaptative_ul_bit_rate_flag) == 0) ? 0 : 1;
    // Update context.
    tkfx_ctx.configuration.tracking_parameters.adaptative_ul_bit_rate_flag  = generic_u8;
    // Write new value in NVM.
    generic_u8 += TKFX_FLAG_NVM_OFFSET;
    nvm_status = NVM_write(NVM_ADDRESS_ADAPTATIVE_UL_BIT_RATE_FLAG, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
}
#endif

#if (!(defined TKFX_MODE_CLI) && (defined SIGFOX_EP_BIDIRECTIONAL))
/*******************************************************************/
static void _TKFX_load_gps_settings(void) {
    // Local variables.
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t nvm_byte = 0;
    // GPS timeout.
    nvm_status = NVM_read(NVM_ADDRESS_GPS_TIMEOUT_SECONDS, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < TKFX_GPS_TIMEOUT_SECONDS_MIN) || (nvm_byte > TKFX_GPS_TIMEOUT_SECONDS_MAX)) {
        // Reset to default value.
        nvm_byte = TKFX_GPS_TIMEOUT_SECONDS_DEFAULT;
        ERROR_stack_add(ERROR_NVM_GPS_TIMEOUT);
    }
    tkfx_ctx.configuration.gps_settings.gps_timeout_seconds = nvm_byte;
    // Moving altitude stability filter.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_GPS_ALTITUDE_STABILITY_FILTER_MOVING, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < (TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET + TKFX_GPS_ALTITUDE_STABILITY_FILTER_MIN)) || (nvm_byte > (TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET + TKFX_GPS_ALTITUDE_STABILITY_FILTER_MAX))) {
        // Reset to default value.
        nvm_byte = (TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET + TKFX_GPS_ALTITUDE_STABILITY_FILTER_MOVING_DEFAULT);
        ERROR_stack_add(ERROR_NVM_GPS_ALTITUDE_STABILITY_FILTER_MOVING);
    }
    tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_moving = (nvm_byte - TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET);
    // Stopped altitude stability filter.
    nvm_byte = 0;
    nvm_status = NVM_read(NVM_ADDRESS_GPS_ALTITUDE_STABILITY_FILTER_STOPPED, &nvm_byte, 1, NVM_DATA_TYPE_BYTE);
    NVM_stack_error(ERROR_BASE_NVM);
    // Check value.
    if ((nvm_byte < (TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET + TKFX_GPS_ALTITUDE_STABILITY_FILTER_MIN)) || (nvm_byte > (TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET + TKFX_GPS_ALTITUDE_STABILITY_FILTER_MAX))) {
        // Reset to default value.
        nvm_byte = (TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET + TKFX_GPS_ALTITUDE_STABILITY_FILTER_STOPPED_DEFAULT);
        ERROR_stack_add(ERROR_NVM_GPS_ALTITUDE_STABILITY_FILTER_STOPPED);
    }
    tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_stopped = (nvm_byte - TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET);
}
#endif

#if (!(defined TKFX_MODE_CLI) && (defined SIGFOX_EP_BIDIRECTIONAL))
/*******************************************************************/
static void _TKFX_store_gps_settings(TKFX_gps_settings_t* new_gps_settings, uint8_t* configuration_status) {
    // Local variables.
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t generic_u8 = 0;
    // Set status to success by default.
    (*configuration_status) = 1;
    // GPS timeout.
    generic_u8 = (new_gps_settings->gps_timeout_seconds);
    if ((generic_u8 >= TKFX_GPS_TIMEOUT_SECONDS_MIN) && (generic_u8 <= TKFX_GPS_TIMEOUT_SECONDS_MAX)) {
        // Update context.
        tkfx_ctx.configuration.gps_settings.gps_timeout_seconds = generic_u8;
        // Write new value in NVM.
        nvm_status = NVM_write(NVM_ADDRESS_GPS_TIMEOUT_SECONDS, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_GPS_TIMEOUT);
        (*configuration_status) = 0;
    }
    // Moving altitude stability filter.
    generic_u8 = (new_gps_settings->gps_altitude_stability_filter_moving);
    if (generic_u8 <= TKFX_GPS_ALTITUDE_STABILITY_FILTER_MAX) {
        // Update context.
        tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_moving = generic_u8;
        // Write new value in NVM.
        generic_u8 += TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET;
        nvm_status = NVM_write(NVM_ADDRESS_GPS_ALTITUDE_STABILITY_FILTER_MOVING, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_GPS_ALTITUDE_STABILITY_FILTER_MOVING);
        (*configuration_status) = 0;
    }
    // Stopped altitude stability filter.
    generic_u8 = (new_gps_settings->gps_altitude_stability_filter_stopped);
    if (generic_u8 <= TKFX_GPS_ALTITUDE_STABILITY_FILTER_MAX) {
        // Update context.
        tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_stopped = generic_u8;
        // Write new value in NVM.
        generic_u8 += TKFX_GPS_ALTITUDE_STABILITY_FILTER_NVM_OFFSET;
        nvm_status = NVM_write(NVM_ADDRESS_GPS_ALTITUDE_STABILITY_FILTER_STOPPED, &generic_u8, 1, NVM_DATA_TYPE_BYTE);
        NVM_stack_error(ERROR_BASE_NVM);
    }
    else {
        ERROR_stack_add(ERROR_SIGFOX_EP_DL_GPS_ALTITUDE_STABILITY_FILTER_STOPPED);
        (*configuration_status) = 0;
    }
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_init_context(void) {
    // Init context.
    tkfx_ctx.state = TKFX_STATE_STARTUP;
    tkfx_ctx.mode = TKFX_MODE_ACTIVE;
    tkfx_ctx.flags.all = 0;
    tkfx_ctx.flags.por = 1;
    tkfx_ctx.flags.error_stack_enable = 1;
    tkfx_ctx.status.all = 0;
    tkfx_ctx.error_stack_last_time_seconds = 0;
    tkfx_ctx.monitoring_last_time_seconds = 0;
    tkfx_ctx.geoloc_last_time_seconds = 0;
    _TKFX_reset_motion_irq_windows();
    tkfx_ctx.motion_irq_last_time_seconds = 0;
#ifdef HW2_0
    tkfx_ctx.charge_toggle_last_time = 0;
#endif
    // Set motion interrupt callback address.
    SENSORS_HW_set_accelerometer_irq_callback(&_TKFX_motion_irq_callback);
#ifdef SIGFOX_EP_BIDIRECTIONAL
    tkfx_ctx.configuration_last_time_seconds = 0;
#else
    tkfx_ctx.configuration.monitoring_period_minutes = TKFX_MONITORING_PERIOD_MINUTES_DEFAULT;
    tkfx_ctx.configuration.tracking_parameters.start_detection_windows = TKFX_START_DETECTION_WINDOWS_DEFAULT;
    tkfx_ctx.configuration.tracking_parameters.start_detection_threshold_irq = TKFX_START_DETECTION_THRESHOLD_IRQ_DEFAULT;
    tkfx_ctx.configuration.tracking_parameters.stop_detection_threshold_minutes = TKFX_STOP_DETECTION_THRESHOLD_MINUTES_DEFAULT;
    tkfx_ctx.configuration.tracking_parameters.geoloc_period_moving_minutes = TKFX_GEOLOC_PERIOD_MOVING_MINUTES_DEFAULT;
    tkfx_ctx.configuration.tracking_parameters.geoloc_period_stopped_hours = TKFX_GEOLOC_PERIOD_STOPPED_HOURS_DEFAULT;
    tkfx_ctx.configuration.tracking_parameters.adaptative_tx_power_flag = 1;
    tkfx_ctx.configuration.tracking_parameters.adaptative_ul_bit_rate_flag = 1;
    tkfx_ctx.configuration.gps_settings.gps_timeout_seconds = TKFX_GPS_TIMEOUT_SECONDS_DEFAULT;
    tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_moving = TKFX_GPS_ALTITUDE_STABILITY_FILTER_MOVING_DEFAULT;
    tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_stopped = TKFX_GPS_ALTITUDE_STABILITY_FILTER_STOPPED_DEFAULT;
#endif
}
#endif

/*******************************************************************/
static void _TKFX_init_hw(void) {
    // Local variables.
    RCC_status_t rcc_status = RCC_SUCCESS;
    RTC_status_t rtc_status = RTC_SUCCESS;
    LPTIM_status_t lptim_status = LPTIM_SUCCESS;
#ifndef TKFX_MODE_DEBUG
    IWDG_status_t iwdg_status = IWDG_SUCCESS;
#endif
#ifdef HW2_0
    LED_status_t led_status = LED_SUCCESS;
#endif
#if ((defined SIGFOX_EP_BIDIRECTIONAL) && !(defined TKFX_MODE_CLI))
    uint8_t unused_status = 0;
#endif
    // Init error stack
    ERROR_stack_init();
    // Init memory.
    NVIC_init();
    // Init power module and clock tree.
    PWR_init();
    rcc_status = RCC_init(NVIC_PRIORITY_CLOCK);
    RCC_stack_error(ERROR_BASE_RCC);
    // Init GPIOs.
    GPIO_init();
    POWER_init();
    EXTI_init();
    // Start independent watchdog.
#ifndef TKFX_MODE_DEBUG
    iwdg_status = IWDG_init();
    IWDG_stack_error(ERROR_BASE_IWDG);
    IWDG_reload();
#endif
    // High speed oscillator.
    rcc_status = RCC_switch_to_hsi();
    RCC_stack_error(ERROR_BASE_RCC);
    // Calibrate clocks.
    rcc_status = RCC_calibrate_internal_clocks(NVIC_PRIORITY_CLOCK_CALIBRATION);
    RCC_stack_error(ERROR_BASE_RCC);
    // Init RTC.
#ifdef TKFX_MODE_CLI
    rtc_status = RTC_init(NULL, NVIC_PRIORITY_RTC);
#else
    rtc_status = RTC_init(&_TKFX_rtc_wakeup_timer_irq_callback, NVIC_PRIORITY_RTC);
#endif
    RTC_stack_error(ERROR_BASE_RTC);
    // Init delay timer.
    lptim_status = LPTIM_init(NVIC_PRIORITY_DELAY);
    LPTIM_stack_error(ERROR_BASE_LPTIM);
#ifdef HW2_0
    // Init LED.
    led_status = LED_init();
    LED_stack_error(ERROR_BASE_LED);
    // Init charge control pin.
    GPIO_configure(&GPIO_CHARGER_DISABLE, GPIO_MODE_OUTPUT, GPIO_TYPE_PUSH_PULL, GPIO_SPEED_LOW, GPIO_PULL_NONE);
    GPIO_write(&GPIO_CHARGER_DISABLE, 0);
#endif
#if ((defined SIGFOX_EP_BIDIRECTIONAL) && !(defined TKFX_MODE_CLI))
    // Load configuration from NVM.
    _TKFX_load_monitoring_period();
    _TKFX_store_monitoring_period(tkfx_ctx.configuration.monitoring_period_minutes, &unused_status);
    _TKFX_load_tracking_parameters();
    _TKFX_store_tracking_parameters(&(tkfx_ctx.configuration.tracking_parameters), &unused_status);
    _TKFX_load_gps_settings();
    _TKFX_store_gps_settings(&(tkfx_ctx.configuration.gps_settings), &unused_status);
#endif
}

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_update_source_storage_voltages(void) {
    // Local variables.
    ANALOG_status_t analog_status = ANALOG_SUCCESS;
    int32_t generic_s32 = 0;
    // Reset data.
    tkfx_ctx.source_voltage_ten_mv = SIGFOX_EP_ERROR_VALUE_SOURCE_VOLTAGE;
    tkfx_ctx.storage_voltage_mv = SIGFOX_EP_ERROR_VALUE_STORAGE_VOLTAGE;
    // Turn ADC on.
    POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_ANALOG, LPTIM_DELAY_MODE_ACTIVE);
    // Perform source voltage measurement.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_SOURCE_VOLTAGE_MV, &generic_s32);
    ANALOG_stack_error(ERROR_BASE_ANALOG);
    if (analog_status == ANALOG_SUCCESS) {
        // Update data.
        tkfx_ctx.source_voltage_ten_mv = (uint16_t) (generic_s32 / 10);
    }
    // Perform storage element voltage measurement.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_STORAGE_VOLTAGE_MV, &generic_s32);
    ANALOG_stack_error(ERROR_BASE_ANALOG);
    if (analog_status == ANALOG_SUCCESS) {
        // Update data.
        tkfx_ctx.storage_voltage_mv = (uint16_t) generic_s32;
    }
    // Turn ADC off.
    POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_ANALOG);
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_update_temperature_humidity(void) {
    // Local variables.)
    MATH_status_t math_status = MATH_SUCCESS;
    int32_t temperature_tenth_degrees = 0;
    uint32_t temperature_signed_magnitude;
    int32_t humidity = 0;
    SHT3X_status_t sht3x_status = SHT3X_SUCCESS;
    // Reset data.
    tkfx_ctx.temperature_tenth_degrees = SIGFOX_EP_ERROR_VALUE_TEMPERATURE;
    tkfx_ctx.humidity_percent = SIGFOX_EP_ERROR_VALUE_HUMIDITY;
    // Turn sensors on.
    POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_STOP);
    // Get temperature and humidity from SHT30.
    sht3x_status = SHT3X_get_temperature_humidity(I2C_ADDRESS_SHT30, &temperature_tenth_degrees, &humidity);
    SHT3X_stack_error(ERROR_BASE_SHT30);
    // Check status.
    if (sht3x_status == SHT3X_SUCCESS) {
       // Convert temperature.
       math_status = MATH_integer_to_signed_magnitude(temperature_tenth_degrees, 11, &temperature_signed_magnitude);
       MATH_stack_error(ERROR_BASE_MATH);
       if (math_status == MATH_SUCCESS) {
           tkfx_ctx.temperature_tenth_degrees = (uint16_t) temperature_signed_magnitude;
       }
       tkfx_ctx.humidity_percent = (uint8_t) humidity;
    }
    // Turn sensors off.
    POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS);
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_update_mode(void) {
    // Local variables.
    ACCELEROMETER_status_t accelerometer_status = ACCELEROMETER_SUCCESS;
    // Measure related data.
    _TKFX_update_source_storage_voltages();
    // Change error value for mode update.
    if (tkfx_ctx.storage_voltage_mv == SIGFOX_EP_ERROR_VALUE_STORAGE_VOLTAGE) {
        tkfx_ctx.mode = TKFX_MODE_LOW_POWER;
    }
    else {
        // Check storage voltage.
        if (tkfx_ctx.storage_voltage_mv > (TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV + TKFX_MODE_SWITCH_HYSTERESIS_MV)) {
            // Active.
            tkfx_ctx.mode = TKFX_MODE_ACTIVE;
        }
        else if (tkfx_ctx.storage_voltage_mv > TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV) {
            // Active or low power.
            if ((tkfx_ctx.mode != TKFX_MODE_ACTIVE) && (tkfx_ctx.mode != TKFX_MODE_LOW_POWER)) {
                tkfx_ctx.mode = TKFX_MODE_ACTIVE;
            }
        }
        else if (tkfx_ctx.storage_voltage_mv > (TKFX_MODE_LOW_POWER_STORAGE_VOLTAGE_THRESHOLD_MV + TKFX_MODE_SWITCH_HYSTERESIS_MV)) {
            // Low power.
            tkfx_ctx.mode = TKFX_MODE_LOW_POWER;
        }
        else if (tkfx_ctx.storage_voltage_mv > TKFX_MODE_LOW_POWER_STORAGE_VOLTAGE_THRESHOLD_MV) {
            // Low power or off.
            if ((tkfx_ctx.mode != TKFX_MODE_LOW_POWER) && (tkfx_ctx.mode != TKFX_MODE_OFF)) {
                tkfx_ctx.mode = TKFX_MODE_LOW_POWER;
            }
        }
        else {
            // Off.
            tkfx_ctx.mode = TKFX_MODE_OFF;
        }
    }
    // Configure accelerometer according to mode.
    if ((tkfx_ctx.mode == TKFX_MODE_ACTIVE) && ((tkfx_ctx.status.accelerometer_state == 0) || (tkfx_ctx.flags.por != 0))) {
        // Active mode.
        POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_STOP);
        accelerometer_status = ACCELEROMETER_write_configuration(ACCELEROMETER_I2C_ADDRESS, &(ACCELEROMETER_CONFIGURATION_ACTIVE[0]), ACCELEROMETER_CONFIGURATION_SIZE_ACTIVE);
        ACCELEROMETER_stack_error();
        POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS);
        // Enable interrupt.
        SENSORS_HW_enable_accelerometer_interrupt();
        // Update status.
        tkfx_ctx.status.accelerometer_state = 1;
    }
    if (((tkfx_ctx.mode == TKFX_MODE_LOW_POWER) || (tkfx_ctx.mode == TKFX_MODE_OFF)) && ((tkfx_ctx.status.accelerometer_state != 0) || (tkfx_ctx.flags.por != 0))) {
        // Sleep mode.
        POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_STOP);
        accelerometer_status = ACCELEROMETER_write_configuration(ACCELEROMETER_I2C_ADDRESS, &(ACCELEROMETER_CONFIGURATION_SLEEP[0]), ACCELEROMETER_CONFIGURATION_SIZE_SLEEP);
        ACCELEROMETER_stack_error();
        POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS);
        // Disable interrupt.
        SENSORS_HW_disable_accelerometer_interrupt();
        // Update status.
        tkfx_ctx.status.accelerometer_state = 0;
    }
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
static void _TKFX_send_sigfox_message(SIGFOX_EP_API_application_message_t* application_message) {
    // Local variables.
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    uint8_t status = 0;
#ifdef HW2_0
    SIGFOX_rc_t sigfox_rc1_custom;
    uint32_t tx_power_dbm_delta = (TKFX_SIGFOX_TX_POWER_DBM_EIRP_MAX - TKFX_SIGFOX_TX_POWER_DBM_EIRP_MIN);
    uint32_t storage_voltage_mv_delta = (TKFX_STORAGE_VOLTAGE_MV_MAX - TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV);
#endif
#ifdef SIGFOX_EP_BIDIRECTIONAL
    SIGFOX_EP_API_message_status_t message_status;
    SIGFOX_EP_dl_payload_t dl_payload;
    int16_t dl_rssi = 0;
    TKFX_tracking_parameters_t new_tracking_parameters;
    TKFX_gps_settings_t new_gps_settings;
    uint8_t configuration_status = 0;
#endif
    // Directly exit of the radio is disabled due to low storage element voltage.
    if (tkfx_ctx.mode == TKFX_MODE_OFF) goto errors;
#ifdef HW2_0
    // Build custom RC structure.
    sigfox_rc1_custom.f_ul_hz = SIGFOX_RC1.f_ul_hz;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    sigfox_rc1_custom.f_dl_hz = SIGFOX_RC1.f_dl_hz;
#endif
    sigfox_rc1_custom.spectrum_access = SIGFOX_RC1.spectrum_access;
#ifdef SIGFOX_EP_PARAMETERS_CHECK
    sigfox_rc1_custom.uplink_bit_rate_capability = SIGFOX_RC1.uplink_bit_rate_capability;
    sigfox_rc1_custom.tx_power_dbm_eirp_max = TKFX_SIGFOX_TX_POWER_DBM_EIRP_MAX;
#endif
    // Library configuration.
    lib_config.rc = &sigfox_rc1_custom;
    // Update storage voltage.
    _TKFX_update_source_storage_voltages();
    // Default RF output power.
    application_message->common_parameters.tx_power_dbm_eirp = TKFX_SIGFOX_TX_POWER_DBM_EIRP_MIN;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    // Keep balanced radio link budget in downlink.
    if ((application_message->bidirectional_flag) == SIGFOX_FALSE) {
#endif
        // Check error value and adaptative TX power flag.
        if ((tkfx_ctx.configuration.tracking_parameters.adaptative_tx_power_flag != 0) && (tkfx_ctx.storage_voltage_mv != SIGFOX_EP_ERROR_VALUE_STORAGE_VOLTAGE)) {
            // Apply clamped linear curve according to storage element voltage.
            if (tkfx_ctx.storage_voltage_mv >= TKFX_STORAGE_VOLTAGE_MV_MAX) {
                application_message->common_parameters.tx_power_dbm_eirp = TKFX_SIGFOX_TX_POWER_DBM_EIRP_MAX;
            }
            else if (tkfx_ctx.storage_voltage_mv >= TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV) {
                application_message->common_parameters.tx_power_dbm_eirp += ((tx_power_dbm_delta * (tkfx_ctx.storage_voltage_mv - TKFX_MODE_ACTIVE_STORAGE_VOLTAGE_THRESHOLD_MV)) / (storage_voltage_mv_delta));
            }
        }
#ifdef SIGFOX_EP_BIDIRECTIONAL
    }
#endif
#else
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
#endif
    // Disable motion interrupts.
    SENSORS_HW_disable_accelerometer_interrupt();
    // Reload watchdog.
    IWDG_reload();
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    SIGFOX_EP_API_check_status(0);
    // Send message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_application_message(application_message);
    SIGFOX_EP_API_check_status(0);
    // Reload watchdog.
    IWDG_reload();
#ifdef SIGFOX_EP_BIDIRECTIONAL
    // Check bidirectional flag.
    if ((application_message->bidirectional_flag) == SIGFOX_TRUE) {
        // Reset status.
        tkfx_ctx.status.daily_downlink = 0;
        // Read message status.
        message_status = SIGFOX_EP_API_get_message_status();
        // Check if downlink data is available.
        if (message_status.field.dl_frame != 0) {
            // Update status.
            tkfx_ctx.status.daily_downlink = 1;
            // Read downlink payload.
            sigfox_ep_api_status = SIGFOX_EP_API_get_dl_payload(dl_payload.frame, SIGFOX_DL_PAYLOAD_SIZE_BYTES, &dl_rssi);
            SIGFOX_EP_API_check_status(0);
            if (sigfox_ep_api_status == SIGFOX_EP_API_SUCCESS) {
                // Parse payload.
                switch (dl_payload.op_code) {
                case SIGFOX_EP_DL_OP_CODE_NOP:
                    // Nothing to do.
                    break;
                case SIGFOX_EP_DL_OP_CODE_RESET:
                    // Set reset request.
                    tkfx_ctx.flags.reset_request = 1;
                    break;
                case SIGOFX_EP_DL_OP_CODE_SET_MONITORING_PERIOD:
                    // Check and store new configuration.
                    _TKFX_store_monitoring_period(dl_payload.set_monitoring_period.monitoring_period_minutes, &configuration_status);
                    break;
                case SIGFOX_EP_DL_OP_CODE_SET_TRACKING_PARAMETERS:
                    // Build new structure.
                    new_tracking_parameters.start_detection_windows = dl_payload.set_tracking_parameters.start_detection_windows;
                    new_tracking_parameters.start_detection_threshold_irq = dl_payload.set_tracking_parameters.start_detection_threshold_irq;
                    new_tracking_parameters.stop_detection_threshold_minutes = dl_payload.set_tracking_parameters.stop_detection_threshold_minutes;
                    new_tracking_parameters.geoloc_period_moving_minutes = dl_payload.set_tracking_parameters.geoloc_period_moving_minutes;
                    new_tracking_parameters.geoloc_period_stopped_hours = dl_payload.set_tracking_parameters.geoloc_period_stopped_hours;
                    new_tracking_parameters.adaptative_tx_power_flag = dl_payload.set_tracking_parameters.adaptative_tx_power_flag;
                    new_tracking_parameters.adaptative_ul_bit_rate_flag = dl_payload.set_tracking_parameters.adaptative_ul_bit_rate_flag;
                    // Check and store new configuration.
                    _TKFX_store_tracking_parameters(&new_tracking_parameters, &configuration_status);
                    break;
                case SIGFOX_EP_DL_OP_CODE_SET_GPS_SETTINGS:
                    // Build new structure.
                    new_gps_settings.gps_timeout_seconds = dl_payload.set_gps_settings.gps_timeout_seconds;
                    new_gps_settings.gps_altitude_stability_filter_moving = dl_payload.set_gps_settings.gps_altitude_stability_filter_moving;
                    new_gps_settings.gps_altitude_stability_filter_stopped = dl_payload.set_gps_settings.gps_altitude_stability_filter_stopped;
                    // Check and store new configuration.
                    _TKFX_store_gps_settings(&new_gps_settings, &configuration_status);
                    break;
                default:
                    ERROR_stack_add(ERROR_SIGFOX_EP_DL_OP_CODE);
                    break;
                }
            }
        }
        // Update status.
        tkfx_ctx.status.configuration_updated = (configuration_status == 0) ? 0 : 1;
    }
#endif
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    SIGFOX_EP_API_check_status(0);
    goto end;
errors:
    SIGFOX_EP_API_close();
    UNUSED(status);
end:
    // Re-enable motion interrupts if enabled.
    if (tkfx_ctx.status.accelerometer_state != 0) {
        // Enable interrupt.
        SENSORS_HW_enable_accelerometer_interrupt();
    }
    return;
}
#endif

#ifndef TKFX_MODE_CLI
/*******************************************************************/
int main(void) {
    // Init board.
    _TKFX_init_context();
    _TKFX_init_hw();
    // Local variables.
    RCC_status_t rcc_status = RCC_SUCCESS;
    GPS_status_t gps_status = GPS_SUCCESS;
    GPS_acquisition_status_t gps_acquisition_status = GPS_ACQUISITION_SUCCESS;
    SIGFOX_EP_API_application_message_t sigfox_ep_application_message;
    SIGFOX_EP_ul_payload_startup_t sigfox_ep_ul_payload_startup;
    SIGFOX_EP_ul_payload_monitoring_t sigfox_ep_ul_payload_monitoring;
    SIGFOX_EP_ul_payload_geoloc_t sigfox_ep_ul_payload_geoloc;
#ifdef HW2_0
    WIFI_status_t wifi_status = WIFI_SUCCESS;
    WIFI_access_point_t wifi_scan_access_point_list[TKFX_WIFI_SCAN_ACCESS_POINT_LIST_SIZE];
    WIFI_scan_results_t wifi_scan_results;
    WIFI_scan_status_t wifi_scan_status = WIFI_SCAN_SUCCESS;
    SIGFOX_EP_ADDON_AW_API_status_t sigfox_ep_addon_aw_status = SIGFOX_EP_ADDON_AW_API_SUCCESS;
    SIGFOX_EP_ADDON_AW_API_access_point_t addon_aw_access_point_list[TKFX_WIFI_SCAN_ACCESS_POINT_LIST_SIZE];
    SIGFOX_EP_ADDON_AW_API_access_point_t* addon_aw_access_point_list_ptr[TKFX_WIFI_SCAN_ACCESS_POINT_LIST_SIZE];
    SIGFOX_EP_ADDON_AW_API_input_data_t addon_aw_input_data;
    uint8_t sigfox_ep_ul_payload_wifi[SIGFOX_EP_ADDON_AW_API_UL_PAYLOAD_SIZE_BYTES];
    uint8_t jdx = 0;
    SIGFOX_EP_ul_payload_geoloc_error_t sigfox_ep_ul_payload_geoloc_error;
#else
    SIGFOX_EP_ul_payload_geoloc_timeout_t sigfox_ep_ul_payload_geoloc_timeout;
#endif
#ifdef SIGFOX_EP_BIDIRECTIONAL
    SIGFOX_EP_ul_payload_configuration_t sigfox_ul_payload_configuration;
#endif
    ERROR_code_t error_code = 0;
    uint8_t sigfox_ep_ul_payload_error_stack[SIGFOX_EP_UL_PAYLOAD_SIZE_ERROR_STACK];
    uint32_t generic_u32_1 = 0;
    uint32_t generic_u32_2 = 0;
    uint8_t generic_u8;
    uint8_t idx = 0;
    // Application message default parameters.
    sigfox_ep_application_message.common_parameters.number_of_frames = 3;
    sigfox_ep_application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    sigfox_ep_application_message.type = SIGFOX_APPLICATION_MESSAGE_TYPE_BYTE_ARRAY;
    sigfox_ep_application_message.ul_payload = SIGFOX_NULL;
    sigfox_ep_application_message.ul_payload_size_bytes = 0;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    sigfox_ep_application_message.bidirectional_flag = SIGFOX_FALSE;
#endif
    // Main loop.
    while (1) {
        // Perform state machine.
        switch (tkfx_ctx.state) {
        case TKFX_STATE_STARTUP:
            IWDG_reload();
            // Fill reset reason and software version.
            sigfox_ep_ul_payload_startup.reset_reason = PWR_get_reset_flags();
            sigfox_ep_ul_payload_startup.major_version = GIT_MAJOR_VERSION;
            sigfox_ep_ul_payload_startup.minor_version = GIT_MINOR_VERSION;
            sigfox_ep_ul_payload_startup.commit_index = GIT_COMMIT_INDEX;
            sigfox_ep_ul_payload_startup.commit_id = GIT_COMMIT_ID;
            sigfox_ep_ul_payload_startup.dirty_flag = GIT_DIRTY_FLAG;
            // Clear reset flags.
            PWR_clear_reset_flags();
            // Send startup message.
            sigfox_ep_application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
            sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ep_ul_payload_startup.frame);
            sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_STARTUP;
            _TKFX_send_sigfox_message(&sigfox_ep_application_message);
#ifdef SIGFOX_EP_BIDIRECTIONAL
            // Compute next state.
            tkfx_ctx.state = TKFX_STATE_CONFIGURATION;
#else
            // Update mode.
            _TKFX_update_mode();
            // Compute next state.
            tkfx_ctx.state = TKFX_STATE_ERROR_STACK;
#endif
            break;
        case TKFX_STATE_MONITORING:
            IWDG_reload();
            // Measure related data.
            _TKFX_update_source_storage_voltages();
            _TKFX_update_temperature_humidity();
            // Update clock status.
            rcc_status = RCC_get_status(RCC_CLOCK_LSE, &generic_u8);
            RCC_stack_error(ERROR_BASE_RCC);
            tkfx_ctx.status.lse_status = (generic_u8 == 0) ? 0b0 : 0b1;
            // Update GPS backup voltage status.
            gps_status = GPS_get_backup_voltage(&generic_u8);
            GPS_stack_error(ERROR_BASE_GPS);
            tkfx_ctx.status.gps_backup_state = (generic_u8 == 0) ? 0b0 : 0b1;
            // Update state.
            tkfx_ctx.status.tracker_state = (tkfx_ctx.mode == TKFX_MODE_ACTIVE) ? 0b1 : 0b0;
            // Build Sigfox frame.
            sigfox_ep_ul_payload_monitoring.temperature_tenth_degrees = tkfx_ctx.temperature_tenth_degrees;
            sigfox_ep_ul_payload_monitoring.humidity_percent = tkfx_ctx.humidity_percent;
            sigfox_ep_ul_payload_monitoring.source_voltage_ten_mv = tkfx_ctx.source_voltage_ten_mv;
            sigfox_ep_ul_payload_monitoring.storage_voltage_mv = tkfx_ctx.storage_voltage_mv;
            sigfox_ep_ul_payload_monitoring.status = tkfx_ctx.status.all;
            // Send uplink monitoring frame.
            sigfox_ep_application_message.common_parameters.ul_bit_rate = (tkfx_ctx.mode == TKFX_MODE_LOW_POWER) ? SIGFOX_UL_BIT_RATE_600BPS : SIGFOX_UL_BIT_RATE_100BPS;
            sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ep_ul_payload_monitoring.frame);
            sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_MONITORING;
            _TKFX_send_sigfox_message(&sigfox_ep_application_message);
            // Clear request.
            tkfx_ctx.flags.monitoring_request = 0;
            // Compute next state.
#ifdef SIGFOX_EP_BIDIRECTIONAL
            tkfx_ctx.state = ((tkfx_ctx.flags.configuration_request != 0) && (tkfx_ctx.status.moving_flag == 0) && (tkfx_ctx.status.alarm_flag == 0)) ? TKFX_STATE_CONFIGURATION : TKFX_STATE_ERROR_STACK;
#else
            tkfx_ctx.state = TKFX_STATE_ERROR_STACK;
#endif
            break;
#ifdef SIGFOX_EP_BIDIRECTIONAL
        case TKFX_STATE_CONFIGURATION:
            IWDG_reload();
            // Clear request and update last time.
            tkfx_ctx.flags.configuration_request = 0;
            tkfx_ctx.configuration_last_time_seconds = RTC_get_uptime_seconds();
            // Build Sigfox frame.
            sigfox_ul_payload_configuration.monitoring_period_minutes = tkfx_ctx.configuration.monitoring_period_minutes;
            sigfox_ul_payload_configuration.start_detection_windows = tkfx_ctx.configuration.tracking_parameters.start_detection_windows;
            sigfox_ul_payload_configuration.start_detection_threshold_irq = tkfx_ctx.configuration.tracking_parameters.start_detection_threshold_irq;
            sigfox_ul_payload_configuration.stop_detection_threshold_minutes = tkfx_ctx.configuration.tracking_parameters.stop_detection_threshold_minutes;
            sigfox_ul_payload_configuration.geoloc_period_moving_minutes = tkfx_ctx.configuration.tracking_parameters.geoloc_period_moving_minutes;
            sigfox_ul_payload_configuration.geoloc_period_stopped_hours = tkfx_ctx.configuration.tracking_parameters.geoloc_period_stopped_hours;
            sigfox_ul_payload_configuration.unused = 0;
            sigfox_ul_payload_configuration.adaptative_tx_power_flag = tkfx_ctx.configuration.tracking_parameters.adaptative_tx_power_flag;
            sigfox_ul_payload_configuration.adaptative_ul_bit_rate_flag = tkfx_ctx.configuration.tracking_parameters.adaptative_ul_bit_rate_flag;
            sigfox_ul_payload_configuration.gps_timeout_seconds = tkfx_ctx.configuration.gps_settings.gps_timeout_seconds;
            sigfox_ul_payload_configuration.gps_altitude_stability_filter_moving = tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_moving;
            sigfox_ul_payload_configuration.gps_altitude_stability_filter_stopped = tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_stopped;
            // Send uplink configuration frame.
            sigfox_ep_application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
            sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ul_payload_configuration.frame);
            sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_CONFIGURATION;
            sigfox_ep_application_message.bidirectional_flag = SIGFOX_TRUE;
            _TKFX_send_sigfox_message(&sigfox_ep_application_message);
            // Reset bidirectional flag.
            sigfox_ep_application_message.bidirectional_flag = SIGFOX_FALSE;
            // Update mode.
            _TKFX_update_mode();
            // Compute next state.
            tkfx_ctx.state = TKFX_STATE_ERROR_STACK;
            break;
#endif
        case TKFX_STATE_GEOLOC_GPS:
            IWDG_reload();
            // Reset output data.
            generic_u32_1 = 0;
            gps_acquisition_status = GPS_ACQUISITION_ERROR_LAST;
            // Check mode.
            if (tkfx_ctx.mode == TKFX_MODE_ACTIVE) {
                // Turn backup on in moving condition.
                if (tkfx_ctx.status.moving_flag != 0) {
                    gps_status = GPS_set_backup_voltage(1);
                    GPS_stack_error(ERROR_BASE_GPS);
                }
                // Configure altitude stability filter.
                generic_u8 = (tkfx_ctx.status.moving_flag == 0) ? tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_stopped : tkfx_ctx.configuration.gps_settings.gps_altitude_stability_filter_moving;
                // Turn GPS on.
                POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_GPS, LPTIM_DELAY_MODE_SLEEP);
                // Get position from GPS.
                gps_status = GPS_get_position(&tkfx_ctx.geoloc_position, generic_u8, tkfx_ctx.configuration.gps_settings.gps_timeout_seconds, &generic_u32_1, &gps_acquisition_status);
                GPS_stack_error(ERROR_BASE_GPS);
                // Turn GPS off.
                POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_GPS);
                // Turn backup off in stopped condition.
                if (tkfx_ctx.status.moving_flag == 0) {
                    gps_status = GPS_set_backup_voltage(0);
                    GPS_stack_error(ERROR_BASE_GPS);
                }
            }
            else {
                gps_acquisition_status = GPS_ACQUISITION_ERROR_LOW_STORAGE_VOLTAGE;
                // Turn backup off.
                gps_status = GPS_set_backup_voltage(0);
                GPS_stack_error(ERROR_BASE_GPS);
            }
            // Compute bit rate according to tracker motion state.
            if (tkfx_ctx.configuration.tracking_parameters.adaptative_ul_bit_rate_flag == 0) {
                sigfox_ep_application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
            }
            else {
                sigfox_ep_application_message.common_parameters.ul_bit_rate = (tkfx_ctx.status.moving_flag == 0) ? SIGFOX_UL_BIT_RATE_100BPS : SIGFOX_UL_BIT_RATE_600BPS;
            }
            // Build Sigfox frame.
            if (gps_acquisition_status == GPS_ACQUISITION_SUCCESS) {
                sigfox_ep_ul_payload_geoloc.latitude_degrees = tkfx_ctx.geoloc_position.lat_degrees;
                sigfox_ep_ul_payload_geoloc.latitude_minutes = tkfx_ctx.geoloc_position.lat_minutes;
                sigfox_ep_ul_payload_geoloc.latitude_seconds = tkfx_ctx.geoloc_position.lat_seconds;
                sigfox_ep_ul_payload_geoloc.latitude_north_flag = tkfx_ctx.geoloc_position.lat_north_flag;
                sigfox_ep_ul_payload_geoloc.longitude_degrees = tkfx_ctx.geoloc_position.long_degrees;
                sigfox_ep_ul_payload_geoloc.longitude_minutes = tkfx_ctx.geoloc_position.long_minutes;
                sigfox_ep_ul_payload_geoloc.longitude_seconds = tkfx_ctx.geoloc_position.long_seconds;
                sigfox_ep_ul_payload_geoloc.longitude_east_flag = tkfx_ctx.geoloc_position.long_east_flag;
                sigfox_ep_ul_payload_geoloc.altitude_meters = tkfx_ctx.geoloc_position.altitude;
                sigfox_ep_ul_payload_geoloc.gps_fix_duration_seconds = generic_u32_1;
                // Update message parameters.
                sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ep_ul_payload_geoloc.frame);
                sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_GEOLOC;
#ifdef HW2_0
                // Send uplink geolocation frame.
                _TKFX_send_sigfox_message(&sigfox_ep_application_message);
                // Compute next state.
                tkfx_ctx.state = TKFX_STATE_ERROR_STACK;
#endif
            }
            else {
#ifdef HW2_0
                sigfox_ep_ul_payload_geoloc_error.gps_acquisition_status = gps_acquisition_status;
                sigfox_ep_ul_payload_geoloc_error.gps_acquisition_duration_seconds = generic_u32_1;
                // Compute next state.
                tkfx_ctx.state = TKFX_STATE_GEOLOC_WIFI;
#else
                // Update message parameters.
                sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ep_ul_payload_geoloc_timeout.frame);
                sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_GEOLOC_TIMEOUT;
#endif
            }
            // Clear request.
            tkfx_ctx.flags.geoloc_request = 0;
#ifndef HW2_0
            // Send uplink geolocation frame.
            _TKFX_send_sigfox_message(&sigfox_ep_application_message);
            // Compute next state.
            tkfx_ctx.state = TKFX_STATE_ERROR_STACK;
#endif
            break;
#ifdef HW2_0
        case TKFX_STATE_GEOLOC_WIFI:
            IWDG_reload();
            // Reset scan duration.
            generic_u32_1 = 0;
            // Check mode.
            if (tkfx_ctx.mode == TKFX_MODE_ACTIVE) {
                // Build result structure.
                wifi_scan_results.access_point_list = (WIFI_access_point_t*) wifi_scan_access_point_list;
                wifi_scan_results.access_point_list_size = TKFX_WIFI_SCAN_ACCESS_POINT_LIST_SIZE;
                // Turn WiFi receiver on.
                POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_TCXO, LPTIM_DELAY_MODE_SLEEP);
                POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_WIFI, LPTIM_DELAY_MODE_SLEEP);
                // Perform passive WiFi scan.
                wifi_status = WIFI_scan(&wifi_scan_results, TKFX_WIFI_SCAN_TIMEOUT_SECONDS, &generic_u32_1, &wifi_scan_status);
                WIFI_stack_error(ERROR_BASE_WIFI);
                // Turn WiFi receiver off.
                POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_WIFI);
                POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_TCXO);
                // Check acquisition status.
                if (wifi_scan_status == WIFI_SCAN_SUCCESS) {
                    // Check if scan results are not empty.
                    if (wifi_scan_results.number_of_access_points_written > 0) {
                        // Copy results.
                        for (idx = 0; idx < wifi_scan_results.number_of_access_points_written; idx++) {
                            // MAC address.
                            for (jdx = 0; jdx < WIFI_MAC_ADDRESS_SIZE_BYTES; jdx++) {
                                addon_aw_access_point_list[idx].mac_address[jdx] = wifi_scan_results.access_point_list[idx].mac_address[jdx];
                            }
                            addon_aw_access_point_list[idx].rssi_dbm = (sfx_s16) wifi_scan_results.access_point_list[idx].rssi_dbm;
                            addon_aw_access_point_list[idx].status = SIGFOX_EP_ADDON_AW_API_ACCESS_POINT_STATUS_NEW;
                            // Update pointer.
                            addon_aw_access_point_list_ptr[idx] = &(addon_aw_access_point_list[idx]);
                        }
                        // Build input data.
                        addon_aw_input_data.access_point_list = (SIGFOX_EP_ADDON_AW_API_access_point_t**) addon_aw_access_point_list_ptr;
                        addon_aw_input_data.access_point_list_size = wifi_scan_results.number_of_access_points_written;
                        // Set Atlas WiFi filters.
                        sigfox_ep_addon_aw_status = SIGFOX_EP_ADDON_AW_API_set_filter((0b1 << SIGFOX_EP_ADDON_AW_API_FILTER_LOCALLY_ADMINISTERED), SIGFOX_EP_ADDON_AW_API_SORTING_RSSI);
                        if (sigfox_ep_addon_aw_status == SIGFOX_EP_ADDON_AW_API_SUCCESS) {
                            // Build payload.
                            sigfox_ep_addon_aw_status = SIGFOX_EP_ADDON_AW_API_build_ul_payload(&addon_aw_input_data, sigfox_ep_ul_payload_wifi, &generic_u8);
                            switch (sigfox_ep_addon_aw_status) {
                            case SIGFOX_EP_ADDON_AW_API_SUCCESS:
                                // Check if there is at lease one valid MAC address to send.
                                if (generic_u8 == 0) {
                                    wifi_scan_status = WIFI_SCAN_ERROR_NONE_ACCESS_POINT_VALID;
                                }
                                break;
                            case SIGFOX_EP_ADDON_AW_API_ERROR_NONE_VALID_ACCESS_POINT:
                                wifi_scan_status = WIFI_SCAN_ERROR_NONE_ACCESS_POINT_VALID;
                                break;
                            default:
                                ERROR_stack_add((ERROR_code_t) (ERROR_BASE_SIGFOX_EP_ADDON_WIFI + sigfox_ep_addon_aw_status));
                                wifi_scan_status = WIFI_SCAN_ERROR_DRIVER_ADDON_AW;
                                break;
                            }
                        }
                        else {
                            ERROR_stack_add((ERROR_code_t) (ERROR_BASE_SIGFOX_EP_ADDON_WIFI + sigfox_ep_addon_aw_status));
                            wifi_scan_status = WIFI_SCAN_ERROR_DRIVER_ADDON_AW;
                        }
                    }
                    else {
                        wifi_scan_status = WIFI_SCAN_ERROR_NONE_ACCESS_POINT_DETECTED;
                    }
                }
            }
            else {
                wifi_scan_status = WIFI_SCAN_ERROR_LOW_STORAGE_VOLTAGE;
            }
            // Check geolocation acquisition status.
            if (wifi_scan_status == WIFI_SCAN_SUCCESS) {
                // Send uplink Atlas WiFi frame.
                // Note: the same bit rate is kept from the GPS step.
                sigfox_ep_application_message.ul_payload = (sfx_u8*) sigfox_ep_ul_payload_wifi;
                sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_ADDON_AW_API_UL_PAYLOAD_SIZE_BYTES;
            }
            else {
                // Update payload.
                sigfox_ep_ul_payload_geoloc_error.wifi_scan_status = wifi_scan_status;
                sigfox_ep_ul_payload_geoloc_error.wifi_scan_duration_seconds = generic_u32_1;
                // Send geolocation error frame.
                sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ep_ul_payload_geoloc_error.frame);
                sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_GEOLOC_ERROR;
            }
            // Send geolocation frame.
            _TKFX_send_sigfox_message(&sigfox_ep_application_message);
            // Compute next state.
            tkfx_ctx.state = TKFX_STATE_ERROR_STACK;
            break;
#endif
        case TKFX_STATE_ERROR_STACK:
            IWDG_reload();
            // Check if blanking time elapsed.
            if (tkfx_ctx.flags.error_stack_enable != 0) {
                // Import Sigfox library error stack.
                ERROR_import_sigfox_stack();
                // Check stack.
                if (ERROR_stack_is_empty() == 0) {
                    // Disable error stack sending and update last time..
                    tkfx_ctx.flags.error_stack_enable = 0;
                    tkfx_ctx.error_stack_last_time_seconds = RTC_get_uptime_seconds();
                    // Read error stack.
                    for (idx = 0; idx < (SIGFOX_EP_UL_PAYLOAD_SIZE_ERROR_STACK >> 1); idx++) {
                        error_code = ERROR_stack_read();
                        sigfox_ep_ul_payload_error_stack[(idx << 1) + 0] = (uint8_t) ((error_code >> 8) & 0x00FF);
                        sigfox_ep_ul_payload_error_stack[(idx << 1) + 1] = (uint8_t) ((error_code >> 0) & 0x00FF);
                    }
                    // Send error stack frame.
                    sigfox_ep_application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
                    sigfox_ep_application_message.ul_payload = (sfx_u8*) (sigfox_ep_ul_payload_error_stack);
                    sigfox_ep_application_message.ul_payload_size_bytes = SIGFOX_EP_UL_PAYLOAD_SIZE_ERROR_STACK;
                    _TKFX_send_sigfox_message(&sigfox_ep_application_message);
                }
            }
            // Compute next state.
            tkfx_ctx.state = TKFX_STATE_TASK_CHECK;
            break;
        case TKFX_STATE_TASK_CHECK:
            IWDG_reload();
            // Read uptime.
            generic_u32_1 = RTC_get_uptime_seconds();
            // Periodic monitoring.
            if (generic_u32_1 >= (tkfx_ctx.monitoring_last_time_seconds + (tkfx_ctx.configuration.monitoring_period_minutes * MATH_SECONDS_PER_MINUTE))) {
                // Set request and update last time.
                tkfx_ctx.flags.monitoring_request = 1;
                tkfx_ctx.status.alarm_flag = 0;
                tkfx_ctx.monitoring_last_time_seconds = generic_u32_1;
            }
#ifdef SIGFOX_EP_BIDIRECTIONAL
            if (generic_u32_1 >= (tkfx_ctx.configuration_last_time_seconds + TKFX_CONFIGURATION_PERIOD_SECONDS)) {
                // Set request.
                tkfx_ctx.flags.configuration_request = 1;
            }
#endif
            // Get current geolocation period.
            generic_u32_2 = ((tkfx_ctx.status.moving_flag == 0) ? (tkfx_ctx.configuration.tracking_parameters.geoloc_period_stopped_hours * MATH_SECONDS_PER_HOUR) : (tkfx_ctx.configuration.tracking_parameters.geoloc_period_moving_minutes * MATH_SECONDS_PER_MINUTE));
            // Periodic geolocation.
            if (generic_u32_1 >= (tkfx_ctx.geoloc_last_time_seconds + generic_u32_2)) {
                // Check mode.
                if (tkfx_ctx.mode == TKFX_MODE_ACTIVE) {
                    // Set request and update last time.
                    tkfx_ctx.flags.geoloc_request = 1;
                    tkfx_ctx.geoloc_last_time_seconds = generic_u32_1;
                    // Update status.
                    tkfx_ctx.status.alarm_flag = 0;
                }
            }
            // Error stack.
            if (generic_u32_1 >= (tkfx_ctx.error_stack_last_time_seconds + TKFX_ERROR_STACK_BLANKING_TIME_SECONDS)) {
                // Enable error stack message.
                tkfx_ctx.flags.error_stack_enable = 1;
            }
            // Start detection.
            if ((tkfx_ctx.status.moving_flag == 0) && (_TKFX_check_motion_irq_windows() != 0) && (tkfx_ctx.mode == TKFX_MODE_ACTIVE)) {
                // Set request and update last time.
                tkfx_ctx.flags.monitoring_request = 1;
                tkfx_ctx.monitoring_last_time_seconds = generic_u32_1;
                tkfx_ctx.geoloc_last_time_seconds = generic_u32_1;
                // Update status.
                tkfx_ctx.status.moving_flag = 1;
                tkfx_ctx.status.alarm_flag = 1;
                // Reset interrupts count.
                _TKFX_reset_motion_irq_windows();
            }
            else {
                // Stop detection.
                if ((tkfx_ctx.status.moving_flag != 0) && (generic_u32_1 >= (tkfx_ctx.motion_irq_last_time_seconds + (tkfx_ctx.configuration.tracking_parameters.stop_detection_threshold_minutes * MATH_SECONDS_PER_MINUTE)))) {
                    // Set request and update last time.
                    tkfx_ctx.flags.monitoring_request = 1;
                    tkfx_ctx.flags.geoloc_request = 1;
                    tkfx_ctx.monitoring_last_time_seconds = generic_u32_1;
                    tkfx_ctx.geoloc_last_time_seconds = generic_u32_1;
                    // Update status.
                    tkfx_ctx.status.moving_flag = 0;
                    tkfx_ctx.status.alarm_flag = 1;
                    // Reset interrupts count.
                    _TKFX_reset_motion_irq_windows();
                }
            }
            // Clear POR flag.
            tkfx_ctx.flags.por = 0;
            // Go to sleep by default.
            tkfx_ctx.state = TKFX_STATE_SLEEP;
            // Check wake-up flags.
            if (tkfx_ctx.flags.geoloc_request != 0) {
                tkfx_ctx.state = TKFX_STATE_GEOLOC_GPS;
            }
            if (tkfx_ctx.flags.monitoring_request != 0) {
                tkfx_ctx.state = TKFX_STATE_MONITORING;
            }
            if (tkfx_ctx.state != TKFX_STATE_SLEEP) {
                // Calibrate clocks.
                rcc_status = RCC_calibrate_internal_clocks(NVIC_PRIORITY_CLOCK_CALIBRATION);
                RCC_stack_error(ERROR_BASE_RCC);
                // Update mode.
                _TKFX_update_mode();
            }
#ifdef HW2_0
            // Enable charge by default.
            GPIO_write(&GPIO_CHARGER_DISABLE, 0);
            // Check if toggle period is reached and if there is no task to do.
            if ((generic_u32_1 >= (tkfx_ctx.charge_toggle_last_time + TKFX_CHARGE_TOGGLE_PERIOD_SECONDS)) && (tkfx_ctx.state == TKFX_STATE_SLEEP)) {
                // Disable charge temporarily.
                GPIO_write(&GPIO_CHARGER_DISABLE, 1);
                // Update last time.
                tkfx_ctx.charge_toggle_last_time = generic_u32_1;
            }
#endif
            break;
        case TKFX_STATE_SLEEP:
#ifdef SIGFOX_EP_BIDIRECTIONAL
            // Check reset request.
            if (tkfx_ctx.flags.reset_request != 0) {
                PWR_software_reset();
            }
#endif
            // Enter stop mode.
            IWDG_reload();
            PWR_enter_deepsleep_mode(PWR_DEEPSLEEP_MODE_STOP);
            IWDG_reload();
            // Check wake-up reason.
            tkfx_ctx.state = TKFX_STATE_TASK_CHECK;
            break;
        default:
            // Unknown state.
            tkfx_ctx.state = TKFX_STATE_TASK_CHECK;
            break;
        }
    }
    return 0;
}
#endif

#ifdef TKFX_MODE_CLI
/*******************************************************************/
int main(void) {
    // Local variables.
    CLI_status_t cli_status = CLI_SUCCESS;
    ACCELEROMETER_status_t accelerometer_status = ACCELEROMETER_SUCCESS;
    // Init board.
    _TKFX_init_hw();
    // Configure accelerometer.
    POWER_enable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_STOP);
    accelerometer_status = ACCELEROMETER_write_configuration(ACCELEROMETER_I2C_ADDRESS, &(ACCELEROMETER_CONFIGURATION_ACTIVE[0]), ACCELEROMETER_CONFIGURATION_SIZE_ACTIVE);
    ACCELEROMETER_stack_error();
    POWER_disable(POWER_REQUESTER_ID_MAIN, POWER_DOMAIN_SENSORS);
    // Init command line interface.
    cli_status = CLI_init();
    CLI_stack_error(ERROR_BASE_CLI);
    // Main loop.
    while (1) {
        // Enter sleep mode.
        IWDG_reload();
        PWR_enter_sleep_mode(PWR_SLEEP_MODE_NORMAL);
        IWDG_reload();
        // Process command line interface.
        cli_status = CLI_process();
        CLI_stack_error(ERROR_BASE_CLI);
    }
    return 0;
}
#endif

