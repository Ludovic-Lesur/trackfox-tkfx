/*
 * gps.h
 *
 *  Created on: 21 aug. 2024
 *      Author: Ludo
 */

#ifndef __GPS_H__
#define __GPS_H__

#include "error.h"
#include "lptim.h"
#include "maths.h"
#include "maxm10x.h"
#include "neom8x.h"
#include "types.h"

/*** GPS macros ***/

#if ((defined HW1_0) || (defined HW1_1))
#define GPS_BOOT_TIME_MS    NEOM8X_BOOT_TIME_MS
#endif
#ifdef HW2_0
#define GPS_BOOT_TIME_MS    MAXM10X_BOOT_TIME_MS
#endif

/*** GPS structures ***/

/*!******************************************************************
 * \enum GPS_status_t
 * \brief GPS driver error codes.
 *******************************************************************/
typedef enum {
    // Driver errors.
    GPS_SUCCESS = 0,
    GPS_ERROR_NULL_PARAMETER,
    GPS_ERROR_PROCESS_CALLBACK,
    // Low level drivers errors.
    GPS_ERROR_BASE_LPTIM = ERROR_BASE_STEP,
    GPS_ERROR_BASE_MATH = (GPS_ERROR_BASE_LPTIM + LPTIM_ERROR_BASE_LAST),
    GPS_ERROR_BASE_NEOM8N = (GPS_ERROR_BASE_MATH + MATH_ERROR_BASE_LAST),
    GPS_ERROR_BASE_MAXM10X = (GPS_ERROR_BASE_NEOM8N + NEOM8X_ERROR_BASE_LAST),
    // Last base value.
    GPS_ERROR_BASE_LAST = (GPS_ERROR_BASE_MAXM10X + MAXM10X_ERROR_BASE_LAST)
} GPS_status_t;

/*!******************************************************************
 * \enum GPS_acquisition_status_t
 * \brief GPS acquisition status.
 *******************************************************************/
typedef enum {
    GPS_ACQUISITION_SUCCESS = 0,
    GPS_ACQUISITION_ERROR_TIMEOUT,
    GPS_ACQUISITION_ERROR_LOW_STORAGE_VOLTAGE,
    GPS_ACQUISITION_ERROR_PROCESS_CALLBACK,
    GPS_ACQUISITION_ERROR_DRIVER_LPTIM,
    GPS_ACQUISITION_ERROR_DRIVER_MATH,
    GPS_ACQUISITION_ERROR_DRIVER_GPS_MODULE,
    GPS_ACQUISITION_ERROR_LAST
} GPS_acquisition_status_t;

/*!******************************************************************
 * \typedef GPS_position_t
 * \brief GPS position structure.
 *******************************************************************/
#if ((defined HW1_0) || (defined HW1_1))
typedef NEOM8X_position_t GPS_position_t;
#endif
#ifdef HW2_0
typedef MAXM10X_position_t GPS_position_t;
#endif

/*** GPS functions ***/

/*!******************************************************************
 * \fn GPS_status_t GPS_init(void)
 * \brief Init GPS driver.
 * \param[in]   none
 * \param[out]  none
 * \retval      Function execution status.
 *******************************************************************/
GPS_status_t GPS_init(void);

/*!******************************************************************
 * \fn GPS_status_t GPS_de_init(void)
 * \brief Release GPS driver.
 * \param[in]   none
 * \param[out]  none
 * \retval      Function execution status.
 *******************************************************************/
GPS_status_t GPS_de_init(void);

/*!******************************************************************
 * \fn GPS_status_t GPS_get_position(GPS_position_t* gps_position, uint8_t altitude_stability_threshold, uint32_t timeout_seconds, uint32_t* acquisition_duration_seconds, GPS_acquisition_status_t* acquisition_status)
 * \brief Perform GPS position acquisition.
 * \param[in]   timeout_seconds: Fix timeout in seconds.
 * \param[in]   altitude_stability_threshold: Threshold of the altitude stability filter.
 * \param[out]  gps_position: Pointer to the GPS position if found.
 * \param[out]  acquisition_duration_seconds; Pointer to integer that will contain the GPS acquisition duration in seconds.
 * \param[out]  acquisition_status: Pointer to the acquisition status.
 * \retval      Function execution status.
 *******************************************************************/
GPS_status_t GPS_get_position(GPS_position_t* gps_position, uint8_t altitude_stability_threshold, uint32_t timeout_seconds, uint32_t* acquisition_duration_seconds, GPS_acquisition_status_t* acquisition_status);

/*!******************************************************************
 * \fn GPS_status_t GPS_set_backup_voltage(uint8_t state)
 * \brief Set GPS backup voltage state.
 * \param[in]   state: 0 to turn off, turn on otherwise.
 * \param[out]  none
 * \retval      Function execution status.
 *******************************************************************/
GPS_status_t GPS_set_backup_voltage(uint8_t state);

/*!******************************************************************
 * \fn GPS_status_t GPS_get_backup_voltage(uint8_t* state)
 * \brief Get GPS backup voltage state.
 * \param[in]   none
 * \param[out]  state: Pointer to the current VBCKP pin state.
 * \retval      Function execution status.
 *******************************************************************/
GPS_status_t GPS_get_backup_voltage(uint8_t* state);

/*******************************************************************/
#define GPS_exit_error(base) { ERROR_check_exit(gps_status, GPS_SUCCESS, base) }

/*******************************************************************/
#define GPS_stack_error(base) { ERROR_check_stack(gps_status, GPS_SUCCESS, base) }

/*******************************************************************/
#define GPS_stack_exit_error(base, code) { ERROR_check_stack_exit(gps_status, GPS_SUCCESS, base, code) }

#endif /* __GPS_H__ */
