/*
 * at.c
 *
 *  Created on: 18 apr. 2020
 *      Author: Ludo
 */

#include "cli.h"

// Peripherals.
#include "i2c_address.h"
#include "iwdg.h"
#include "lptim.h"
#include "nvic_priority.h"
#include "nvm.h"
#include "nvm_address.h"
#include "pwr.h"
#include "rcc.h"
// Utils.
#include "at_slave.h"
#include "error.h"
#include "maths.h"
#include "parser.h"
#include "strings.h"
#include "terminal_instance.h"
#include "types.h"
// Components.
#include "lr11xx.h"
#include "s2lp.h"
#include "sht3x.h"
// Middleware.
#include "analog.h"
#include "gps.h"
#include "power.h"
#include "wifi.h"
// Sigfox.
#include "manuf/rf_api.h"
#include "rfe.h"
#include "sigfox_ep_addon_rfp_api.h"
#include "sigfox_ep_api.h"
#include "sigfox_error.h"
#include "sigfox_rc.h"
#include "sigfox_types.h"
// Applicative.
#include "error_base.h"
#include "tkfx_flags.h"
#include "version.h"

#ifdef TKFX_MODE_CLI

/*** CLI local macros ***/

#define CLI_CHAR_SEPARATOR                      STRING_CHAR_COMMA
#define CLI_RSSI_REPORT_PERIOD_MS               500
#define CLI_TEMPERATURE_STRING_SIZE             5

#define CLI_WIFI_SCAN_ACCESS_POINT_LIST_SIZE    8
#define CLI_WIFI_SCAN_TIMEOUT_SECONDS           30

/*** CLI local structures ***/

/*******************************************************************/
typedef struct {
    volatile uint8_t at_slave_process_flag;
    PARSER_context_t* at_parser_ptr;
} CLI_context_t;

/*** CLI local functions declaration ***/

static AT_SLAVE_status_t _CLI_z_callback(void);
static AT_SLAVE_status_t _CLI_rcc_callback(void);
static AT_SLAVE_status_t _CLI_get_ep_id_callback(void);
static AT_SLAVE_status_t _CLI_set_ep_id_callback(void);
static AT_SLAVE_status_t _CLI_get_ep_key_callback(void);
static AT_SLAVE_status_t _CLI_set_ep_key_callback(void);
static AT_SLAVE_status_t _CLI_adc_callback(void);
static AT_SLAVE_status_t _CLI_ths_callback(void);
static AT_SLAVE_status_t _CLI_acc_callback(void);
static AT_SLAVE_status_t _CLI_gps_callback(void);
#ifdef SIGFOX_EP_CONTROL_KEEP_ALIVE_MESSAGE
static AT_SLAVE_status_t _CLI_so_callback(void);
#endif
static AT_SLAVE_status_t _CLI_sb_callback(void);
static AT_SLAVE_status_t _CLI_sf_callback(void);
static AT_SLAVE_status_t _CLI_tm_callback(void);
static AT_SLAVE_status_t _CLI_cw_callback(void);
#ifdef SIGFOX_EP_BIDIRECTIONAL
static AT_SLAVE_status_t _CLI_rssi_callback(void);
#endif
#ifdef HW2_0
static AT_SLAVE_status_t _CLI_lr11xx_callback(void);
static AT_SLAVE_status_t _CLI_wifi_callback(void);
#endif

/*** CLI local global variables ***/

static const AT_SLAVE_command_t CLI_COMMANDS_LIST[] = {
    {
        .syntax = "Z",
        .parameters = NULL,
        .description = "Reset MCU",
        .callback = &_CLI_z_callback
    },
    {
        .syntax = "$RCC?",
        .parameters = NULL,
        .description = "Get clocks frequency",
        .callback = &_CLI_rcc_callback
    },
    {
        .syntax = "$ID?",
        .parameters = NULL,
        .description = "Get Sigfox EP ID",
        .callback = &_CLI_get_ep_id_callback
    },
    {
        .syntax = "$ID=",
        .parameters = "<id[hex]>",
        .description = "Set Sigfox EP ID",
        .callback = &_CLI_set_ep_id_callback
    },
    {
        .syntax = "$KEY?",
        .parameters = NULL,
        .description = "Get Sigfox EP key",
        .callback = &_CLI_get_ep_key_callback
    },
    {
        .syntax = "$KEY=",
        .parameters = "<key[hex]>",
        .description = "Set Sigfox EP key",
        .callback = &_CLI_set_ep_key_callback
    },
    {
        .syntax = "$ADC?",
        .parameters = NULL,
        .description = "Read analog measurements",
        .callback = &_CLI_adc_callback
    },
    {
        .syntax = "$THS?",
        .parameters = NULL,
        .description = "Read temperature and humidity",
        .callback = &_CLI_ths_callback
    },
    {
        .syntax = "$ACC?",
        .parameters = NULL,
        .description = "Read accelerometer chip ID",
        .callback = &_CLI_acc_callback
    },
    {
        .syntax = "$GPS=",
        .parameters = "<timeout[s]>",
        .description = "Get GPS position",
        .callback = &_CLI_gps_callback
    },
#ifdef SIGFOX_EP_CONTROL_KEEP_ALIVE_MESSAGE
    {
        .syntax = "$SO",
        .parameters = NULL,
        .description = "Sigfox send control keep-alive",
        .callback = &_CLI_so_callback
    },
#endif
    {
        .syntax = "$SB=",
        .parameters = "<data[bit]>,(<bidir_flag[bit]>)",
        .description = "Sigfox send bit",
        .callback = &_CLI_sb_callback
    },
    {
        .syntax = "$SF=",
        .parameters = "<data[hex]>,(<bidir_flag[bit]>)",
        .description = "Sigfox send frame",
        .callback = &_CLI_sf_callback
    },
    {
        .syntax = "$TM=",
        .parameters = "<bit_rate_index[dec]>,<test_mode_reference[dec]>",
        .description = "Sigfox RFP test mode",
        .callback = _CLI_tm_callback
    },
    {
        .syntax = "$CW=",
        .parameters = "<frequency[hz]>,<enable[bit]>,(<output_power[dbm]>)",
        .description = "Continuous wave",
        .callback = &_CLI_cw_callback
    },
#ifdef SIGFOX_EP_BIDIRECTIONAL
    {
        .syntax = "$RSSI=",
        .parameters = "<frequency[hz]>,<duration[s]>",
        .description = "Continuous RSSI measurement",
        .callback = &_CLI_rssi_callback
    },
#endif
#ifdef HW2_0
    {
        .syntax = "$LR11XX?",
        .parameters = NULL,
        .description = "Get LR11xx version",
        .callback = &_CLI_lr11xx_callback
    },
    {
        .syntax = "$WIFI?",
        .parameters = NULL,
        .description = "Perform passive WiFi scan",
        .callback = &_CLI_wifi_callback
    },
#endif
};

static CLI_context_t cli_ctx = {
    .at_slave_process_flag = 0,
    .at_parser_ptr = NULL
};

/*** CLI local functions ***/

/*******************************************************************/
#define _CLI_check_driver_status(driver_status, driver_success, driver_error_base) { \
    /* Check value */ \
    if (driver_status != driver_success) { \
        /* Stack error */ \
        ERROR_stack_add((ERROR_code_t) (driver_error_base + driver_status)); \
        /* Exit with execution error */ \
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION; \
        goto errors; \
    } \
}

/*******************************************************************/
static void _CLI_at_slave_process_callback(void) {
    // Set local flag.
    cli_ctx.at_slave_process_flag = 1;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_z_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    // Execute command.
    PWR_software_reset();
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_rcc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    RCC_status_t rcc_status = RCC_SUCCESS;
    char_t* rcc_clock_name[RCC_CLOCK_LAST - 1] = { "SYS", "HSI", "MSI", "HSE", "PLL", "LSI", "LSE" };
    uint8_t rcc_clock_index = 0;
    uint8_t clock_status = 0;
    uint32_t clock_frequency = 0;
    uint8_t idx = 0;
    // Calibrate clocks.
    rcc_status = RCC_calibrate_internal_clocks(NVIC_PRIORITY_CLOCK_CALIBRATION);
    _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
    // Clocks loop.
    for (idx = 0; idx < (RCC_CLOCK_LAST - 1); idx++) {
        // Convert to RCC clock index.
        rcc_clock_index = (RCC_CLOCK_NONE + 1 + idx);
        // Read status.
        rcc_status = RCC_get_status(rcc_clock_index, &clock_status);
        _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
        // Read frequency.
        rcc_status = RCC_get_frequency_hz(rcc_clock_index, &clock_frequency);
        _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
        // Print data.
        AT_SLAVE_REPLY_ADD_STRING(rcc_clock_name[idx]);
        AT_SLAVE_REPLY_ADD_STRING((clock_status == 0) ? ":OFF:" : ":ON:");
        AT_SLAVE_REPLY_ADD_INTEGER((int32_t) clock_frequency, STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("Hz");
        AT_SLAVE_REPLY_SEND();
    }
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_get_ep_id_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_id[SIGFOX_EP_ID_SIZE_BYTES];
    // Retrieve device ID in NVM.
    nvm_status = NVM_read(NVM_ADDRESS_SIGFOX_EP_ID, sigfox_ep_id, SIGFOX_EP_ID_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
    // Print device ID.
    AT_SLAVE_REPLY_BYTE_ARRAY(sigfox_ep_id, SIGFOX_EP_ID_SIZE_BYTES, 0);
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_set_ep_id_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_id[SIGFOX_EP_ID_SIZE_BYTES];
    uint32_t unused = 0;
    // Read ID parameter.
    parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, SIGFOX_EP_ID_SIZE_BYTES, 1, sigfox_ep_id, &unused);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Write device ID in NVM.
    nvm_status = NVM_write(NVM_ADDRESS_SIGFOX_EP_ID, sigfox_ep_id, SIGFOX_EP_ID_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_get_ep_key_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_key[SIGFOX_EP_KEY_SIZE_BYTES];
    // Retrieve device key in NVM.
    nvm_status = NVM_read(NVM_ADDRESS_SIGFOX_EP_KEY, sigfox_ep_key, SIGFOX_EP_KEY_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
    // Print device key.
    AT_SLAVE_REPLY_BYTE_ARRAY(sigfox_ep_key, SIGFOX_EP_KEY_SIZE_BYTES, 0);
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_set_ep_key_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NVM_status_t nvm_status = NVM_SUCCESS;
    uint8_t sigfox_ep_key[SIGFOX_EP_KEY_SIZE_BYTES];
    uint32_t unused = 0;
    // Read key parameter.
    parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, SIGFOX_EP_KEY_SIZE_BYTES, 1, sigfox_ep_key, &unused);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Write device key in NVM.
    nvm_status = NVM_write(NVM_ADDRESS_SIGFOX_EP_KEY, sigfox_ep_key, SIGFOX_EP_KEY_SIZE_BYTES, NVM_DATA_TYPE_BYTE);
    _CLI_check_driver_status(nvm_status, NVM_SUCCESS, ERROR_BASE_NVM);
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_adc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    ANALOG_status_t analog_status = ANALOG_SUCCESS;
    int32_t generic_s32 = 0;
    // Turn analog front-end on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG, LPTIM_DELAY_MODE_ACTIVE);
    // MCU voltage.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_MCU_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_STRING("mcu_voltage=");
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
    // MCU temperature.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_MCU_TEMPERATURE_DEGREES, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_STRING("mcu_temperature=");
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("dC");
    AT_SLAVE_REPLY_SEND();
    // Source voltage.
    AT_SLAVE_REPLY_ADD_STRING("source_voltage=");
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_SOURCE_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
    // Supercap voltage.
    AT_SLAVE_REPLY_ADD_STRING("storage_voltage=");
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_STORAGE_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG);
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_ths_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    SHT3X_status_t sht3x_status = SHT3X_SUCCESS;
    int32_t temperature_tenth_degrees = 0;
    char_t temperature_str[CLI_TEMPERATURE_STRING_SIZE] = { STRING_CHAR_NULL };
    int32_t humidity_percent = 0;
    // Turn digital sensors on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_SLEEP);
    // Perform measurements.
    sht3x_status = SHT3X_get_temperature_humidity(I2C_ADDRESS_SHT30, &temperature_tenth_degrees, &humidity_percent);
    _CLI_check_driver_status(sht3x_status, SHT3X_SUCCESS, ERROR_BASE_SHT30);
    // Read and print data.
    // Temperature.
    STRING_integer_to_floating_decimal_string(temperature_tenth_degrees, 1, (CLI_TEMPERATURE_STRING_SIZE - 1), (char_t*) temperature_str);
    AT_SLAVE_REPLY_ADD_STRING("T=");
    AT_SLAVE_REPLY_ADD_STRING(temperature_str);
    AT_SLAVE_REPLY_ADD_STRING("dC");
    AT_SLAVE_REPLY_SEND();
    // Humidity.
    AT_SLAVE_REPLY_ADD_STRING("H=");
    AT_SLAVE_REPLY_ADD_INTEGER(humidity_percent, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("%");
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS);
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_acc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    uint8_t chip_id = 0;
    // Turn digital sensors on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS, LPTIM_DELAY_MODE_SLEEP);
    // Get chip ID.
#ifdef HW2_0
    FXLS89XXXX_status_t fxls89xxxx_status = FXLS89XXXX_get_id(I2C_ADDRESS_FXLS8974CF, &chip_id);
    _CLI_check_driver_status(fxls89xxxx_status, FXLS89XXXX_SUCCESS, ERROR_BASE_FXLS8974CF);
#else
    MMA865XFC_status_t mma865xfc_status = MMA865XFC_get_id(I2C_ADDRESS_MMA8653FC, &chip_id);
    _CLI_check_driver_status(mma865xfc_status, MMA865XFC_SUCCESS, ERROR_BASE_MMA8653FC);
#endif
    // Print data.
    AT_SLAVE_REPLY_ADD_STRING("Accelerometer chip ID=");
    AT_SLAVE_REPLY_ADD_INTEGER(chip_id, STRING_FORMAT_HEXADECIMAL, 1);
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_SENSORS);
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_gps_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    GPS_status_t gps_status = GPS_SUCCESS;
    GPS_position_t gps_position;
    GPS_acquisition_status_t acquisition_status = GPS_ACQUISITION_ERROR_LAST;
    int32_t timeout_seconds = 0;
    uint32_t fix_duration_seconds = 0;
    // Read timeout parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &timeout_seconds);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Turn GPS and analog front-end to monitor storage element voltage.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG, LPTIM_DELAY_MODE_SLEEP);
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_GPS, LPTIM_DELAY_MODE_SLEEP);
    // Perform time acquisition.
    gps_status = GPS_get_position(&gps_position, 0, (uint32_t) timeout_seconds, &fix_duration_seconds, &acquisition_status);
    _CLI_check_driver_status(gps_status, GPS_SUCCESS, ERROR_BASE_GPS);
    // Check status.
    if (acquisition_status == GPS_ACQUISITION_SUCCESS) {
        // Latitude.
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.lat_degrees), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("d");
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.lat_minutes), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("'");
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.lat_seconds), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("''");
        AT_SLAVE_REPLY_ADD_STRING(((gps_position.lat_north_flag) == 0) ? "S" : "N");
        // Longitude.
        AT_SLAVE_REPLY_ADD_STRING(":");
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.long_degrees), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("d");
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.long_minutes), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("'");
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.long_seconds), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("''");
        AT_SLAVE_REPLY_ADD_STRING(((gps_position.long_east_flag) == 0) ? "W" : "E");
        // Altitude.
        AT_SLAVE_REPLY_ADD_STRING(":");
        AT_SLAVE_REPLY_ADD_INTEGER((gps_position.altitude), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("m:");
    }
    else {
        AT_SLAVE_REPLY_ADD_STRING("TIMEOUT:");
    }
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) fix_duration_seconds, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("s");
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_GPS);
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG);
    return status;
}

#ifdef SIGFOX_EP_BIDIRECTIONAL
/*******************************************************************/
static void _CLI_print_dl_payload(sfx_u8* dl_payload, sfx_u8 dl_payload_size, sfx_s16 rssi_dbm) {
    // Local variables.
    uint8_t idx = 0;
    // Print DL payload.
    AT_SLAVE_REPLY_ADD_STRING("+RX=");
    for (idx = 0; idx < dl_payload_size; idx++) {
        AT_SLAVE_REPLY_ADD_INTEGER(dl_payload[idx], STRING_FORMAT_HEXADECIMAL, 0);
    }
    AT_SLAVE_REPLY_ADD_STRING(":");
    AT_SLAVE_REPLY_ADD_INTEGER(rssi_dbm, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("dBm");
    AT_SLAVE_REPLY_SEND();
}
#endif

#ifdef SIGFOX_EP_BIDIRECTIONAL
/*******************************************************************/
static AT_SLAVE_status_t _CLI_read_print_dl_payload(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_message_status_t message_status;
    sfx_u8 dl_payload[SIGFOX_DL_PAYLOAD_SIZE_BYTES];
    sfx_s16 dl_rssi_dbm = 0;
    // Get message status.
    message_status = SIGFOX_EP_API_get_message_status();
    // Check downlink status.
    if (message_status.field.dl_frame == 0) {
        AT_SLAVE_REPLY_ADD_STRING("+RX=timeout");
        AT_SLAVE_REPLY_SEND();
    }
    else {
        // Read downlink payload.
        sigfox_ep_api_status = SIGFOX_EP_API_get_dl_payload(dl_payload, SIGFOX_DL_PAYLOAD_SIZE_BYTES, &dl_rssi_dbm);
        _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
        // Print downlink payload.
        _CLI_print_dl_payload(dl_payload, SIGFOX_DL_PAYLOAD_SIZE_BYTES, dl_rssi_dbm);
    }
errors:
    return status;
}
#endif

#ifdef SIGFOX_EP_CONTROL_KEEP_ALIVE_MESSAGE
/*******************************************************************/
static AT_SLAVE_status_t _CLI_so_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    SIGFOX_EP_API_control_message_t control_message;
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
    // Default control message parameters.
    control_message.type = SIGFOX_CONTROL_MESSAGE_TYPE_KEEP_ALIVE;
    control_message.common_parameters.number_of_frames = 3;
    control_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Send application message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_control_message(&control_message);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    goto end;
errors:
    SIGFOX_EP_API_close();
end:
    return status;
}
#endif

/*******************************************************************/
static AT_SLAVE_status_t _CLI_sb_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    SIGFOX_EP_API_application_message_t application_message;
    int32_t ul_bit = 0;
    int32_t bidir_flag = 0;
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
    // Default application message parameters.
    application_message.common_parameters.number_of_frames = 3;
    application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    application_message.ul_payload = SIGFOX_NULL;
    application_message.ul_payload_size_bytes = 0;
    // First try with 2 parameters.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, CLI_CHAR_SEPARATOR, &ul_bit);
    if (parser_status == PARSER_SUCCESS) {
        // Try parsing downlink request parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &bidir_flag);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.type = (SIGFOX_APPLICATION_MESSAGE_TYPE_BIT0 + ul_bit);
#ifdef SIGFOX_EP_BIDIRECTIONAL
        application_message.bidirectional_flag = bidir_flag;
#endif
    }
    else {
        // Try with 1 parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &ul_bit);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.type = (SIGFOX_APPLICATION_MESSAGE_TYPE_BIT0 + ul_bit);
#ifdef SIGFOX_EP_BIDIRECTIONAL
        application_message.bidirectional_flag = 0;
#endif
    }
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Send application message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_application_message(&application_message);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
#ifdef SIGFOX_EP_BIDIRECTIONAL
    // Read and print DL payload if needed.
    if ((application_message.bidirectional_flag) == SIGFOX_TRUE) {
        status = _CLI_read_print_dl_payload();
        if (status != AT_SLAVE_SUCCESS) goto errors;
    }
#endif
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    goto end;
errors:
    SIGFOX_EP_API_close();
end:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_sf_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    SIGFOX_EP_API_status_t sigfox_ep_api_status = SIGFOX_EP_API_SUCCESS;
    SIGFOX_EP_API_config_t lib_config;
    SIGFOX_EP_API_application_message_t application_message;
    sfx_u8 data[SIGFOX_UL_PAYLOAD_MAX_SIZE_BYTES];
    uint32_t extracted_size = 0;
    int32_t bidir_flag = 0;
    // Library configuration.
    lib_config.rc = &SIGFOX_RC1;
    // Default application message parameters.
    application_message.common_parameters.number_of_frames = 3;
    application_message.common_parameters.ul_bit_rate = SIGFOX_UL_BIT_RATE_100BPS;
    application_message.type = SIGFOX_APPLICATION_MESSAGE_TYPE_BYTE_ARRAY;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    application_message.bidirectional_flag = 0;
#endif
    application_message.ul_payload = SIGFOX_NULL;
    application_message.ul_payload_size_bytes = 0;
    // First try with 2 parameters.
    parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, CLI_CHAR_SEPARATOR, SIGFOX_UL_PAYLOAD_MAX_SIZE_BYTES, 0, data, &extracted_size);
    if (parser_status == PARSER_SUCCESS) {
        // Try parsing downlink request parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &bidir_flag);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.ul_payload = (sfx_u8*) data;
        application_message.ul_payload_size_bytes = extracted_size;
#ifdef SIGFOX_EP_BIDIRECTIONAL
        application_message.bidirectional_flag = bidir_flag;
#endif
    }
    else {
        // Try with 1 parameter.
        parser_status = PARSER_get_byte_array(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, SIGFOX_UL_PAYLOAD_MAX_SIZE_BYTES, 0, data, &extracted_size);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update parameters.
        application_message.ul_payload = (sfx_u8*) data;
        application_message.ul_payload_size_bytes = extracted_size;
    }
    // Open library.
    sigfox_ep_api_status = SIGFOX_EP_API_open(&lib_config);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    // Send application message.
    sigfox_ep_api_status = SIGFOX_EP_API_send_application_message(&application_message);
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
#ifdef SIGFOX_EP_BIDIRECTIONAL
    // Read and print DL payload if needed.
    if ((application_message.bidirectional_flag) == SIGFOX_TRUE) {
        status = _CLI_read_print_dl_payload();
        if (status != AT_SLAVE_SUCCESS) goto errors;
    }
#endif
    // Close library.
    sigfox_ep_api_status = SIGFOX_EP_API_close();
    _CLI_check_driver_status(sigfox_ep_api_status, SIGFOX_EP_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_SIGFOX_EP_API * ERROR_BASE_STEP)));
    goto end;
errors:
    SIGFOX_EP_API_close();
end:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_tm_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    SIGFOX_EP_ADDON_RFP_API_status_t sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_SUCCESS;
    SIGFOX_EP_ADDON_RFP_API_config_t addon_config;
    SIGFOX_EP_ADDON_RFP_API_test_mode_t test_mode;
    int32_t bit_rate_index = 0;
    int32_t test_mode_reference = 0;
    // Read bit rate.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &bit_rate_index);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Read test mode parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &test_mode_reference);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Addon configuration.
    addon_config.rc = &SIGFOX_RC1;
    // Test mode parameters.
    test_mode.test_mode_reference = (SIGFOX_EP_ADDON_RFP_API_test_mode_reference_t) test_mode_reference;
    test_mode.ul_bit_rate = (SIGFOX_ul_bit_rate_t) bit_rate_index;
#ifndef SIGFOX_EP_TX_POWER_DBM_EIRP
    test_mode.tx_power_dbm_eirp = 14;
#endif
#ifdef SIGFOX_EP_BIDIRECTIONAL
    test_mode.downlink_cplt_cb = &_CLI_print_dl_payload;
#endif
    // Open addon.
    sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_open(&addon_config);
    _CLI_check_driver_status(sigfox_ep_addon_rfp_status, SIGFOX_EP_ADDON_RFP_API_SUCCESS, ERROR_BASE_SIGFOX_EP_ADDON_RFP);
    // Call test mode function.
    sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_test_mode(&test_mode);
    _CLI_check_driver_status(sigfox_ep_addon_rfp_status, SIGFOX_EP_ADDON_RFP_API_SUCCESS, ERROR_BASE_SIGFOX_EP_ADDON_RFP);
    // Close addon.
    sigfox_ep_addon_rfp_status = SIGFOX_EP_ADDON_RFP_API_close();
    _CLI_check_driver_status(sigfox_ep_addon_rfp_status, SIGFOX_EP_ADDON_RFP_API_SUCCESS, ERROR_BASE_SIGFOX_EP_ADDON_RFP);
    goto end;
errors:
    SIGFOX_EP_ADDON_RFP_API_close();
end:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_cw_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    RF_API_status_t rf_api_status = RF_API_SUCCESS;
    RF_API_radio_parameters_t radio_params;
    int32_t enable = 0;
    int32_t frequency_hz = 0;
    int32_t power_dbm = 0;
    // Set common radio parameters.
    radio_params.rf_mode = RF_API_MODE_TX;
    radio_params.modulation = RF_API_MODULATION_NONE;
    radio_params.bit_rate_bps = 0;
#ifdef SIGFOX_EP_BIDIRECTIONAL
    radio_params.deviation_hz = 0;
#endif
    // Read frequency parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &frequency_hz);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Update radio configuration.
    radio_params.frequency_hz = (sfx_u32) frequency_hz;
    // First try with 3 parameters.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, CLI_CHAR_SEPARATOR, &enable);
    if (parser_status == PARSER_SUCCESS) {
        // There is a third parameter, try to parse power.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &power_dbm);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update radio configuration.
        radio_params.tx_power_dbm_eirp = (sfx_s8) power_dbm;
    }
    else {
        // Power is not given, try to parse enable as last parameter.
        parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &enable);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Update radio configuration.
#ifdef SIGFOX_EP_TX_POWER_DBM_EIRP
        radio_params.tx_power_dbm_eirp = SIGFOX_EP_TX_POWER_DBM_EIRP;
#else
        radio_params.tx_power_dbm_eirp = 14;
#endif
    }
    // Stop CW.
    rf_api_status = RF_API_de_init();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    rf_api_status = RF_API_sleep();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    // Restart if required.
    if (enable != 0) {
        // Init radio.
        rf_api_status = RF_API_wake_up();
        _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
        rf_api_status = RF_API_init(&radio_params);
        _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
        // Start CW.
        rf_api_status = RF_API_start_continuous_wave();
        _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    }
    goto end;
errors:
    RF_API_de_init();
    RF_API_sleep();
end:
    return status;
}

#ifdef SIGFOX_EP_BIDIRECTIONAL
/*******************************************************************/
static AT_SLAVE_status_t _CLI_rssi_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    RF_API_status_t rf_api_status = RF_API_SUCCESS;
    LPTIM_status_t lptim_status = LPTIM_SUCCESS;
#ifdef HW2_0
    LR11XX_status_t lr11xx_status = LR11XX_SUCCESS;
    RFE_status_t rfe_status = RFE_SUCCESS;
#else
    S2LP_status_t s2lp_status = S2LP_SUCCESS;
#endif
    RF_API_radio_parameters_t radio_params;
    int32_t frequency_hz = 0;
    int32_t duration_seconds = 0;
    int16_t rssi_dbm = 0;
    uint32_t report_loop = 0;
    // Read frequency parameter.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &frequency_hz);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Read duration parameters.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &duration_seconds);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Radio configuration.
    radio_params.rf_mode = RF_API_MODE_RX;
    radio_params.frequency_hz = (sfx_u32) frequency_hz;
    radio_params.modulation = RF_API_MODULATION_NONE;
    radio_params.bit_rate_bps = 0;
#ifdef SIGFOX_EP_TX_POWER_DBM_EIRP
    radio_params.tx_power_dbm_eirp = SIGFOX_EP_TX_POWER_DBM_EIRP;
#else
    radio_params.tx_power_dbm_eirp = 14;
#endif
    radio_params.deviation_hz = 0;
    // Init radio.
    rf_api_status = RF_API_wake_up();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    rf_api_status = RF_API_init(&radio_params);
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    // Start continuous listening.
#ifdef HW2_0
    lr11xx_status = LR11XX_set_mode(LR11XX_MODE_RX);
    _CLI_check_driver_status(lr11xx_status, LR11XX_SUCCESS, ERROR_BASE_LR1110);
#else
    s2lp_status = S2LP_send_command(S2LP_COMMAND_READY);
    _CLI_check_driver_status(s2lp_status, S2LP_SUCCESS, ERROR_BASE_S2LP);
    s2lp_status = S2LP_wait_for_state(S2LP_STATE_READY);
    _CLI_check_driver_status(s2lp_status, S2LP_SUCCESS, ERROR_BASE_S2LP);
    s2lp_status = S2LP_send_command(S2LP_COMMAND_RX);
    _CLI_check_driver_status(s2lp_status, S2LP_SUCCESS, ERROR_BASE_S2LP);
#endif
    // Measurement loop.
    while (report_loop < ((uint32_t) ((duration_seconds * 1000) / CLI_RSSI_REPORT_PERIOD_MS))) {
        // Read RSSI.
#ifdef HW2_0
        rfe_status = RFE_get_rssi(LR11XX_RSSI_TYPE_INSTANTANEOUS, &rssi_dbm);
        _CLI_check_driver_status(rfe_status, RFE_SUCCESS, ERROR_BASE_RFE);
#else
        s2lp_status = S2LP_get_rssi(S2LP_RSSI_TYPE_RUN, &rssi_dbm);
        _CLI_check_driver_status(s2lp_status, S2LP_SUCCESS, ERROR_BASE_S2LP);
#endif
        // Print RSSI.
        AT_SLAVE_REPLY_ADD_INTEGER(rssi_dbm, STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("dBm");
        AT_SLAVE_REPLY_SEND();
        // Report delay.
        lptim_status = LPTIM_delay_milliseconds(CLI_RSSI_REPORT_PERIOD_MS, LPTIM_DELAY_MODE_ACTIVE);
        _CLI_check_driver_status(lptim_status, LPTIM_SUCCESS, ERROR_BASE_LPTIM);
        report_loop++;
        // Reload watchdog.
        IWDG_reload();
    }
    // Turn radio off.
    rf_api_status = RF_API_de_init();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    rf_api_status = RF_API_sleep();
    _CLI_check_driver_status(rf_api_status, RF_API_SUCCESS, (ERROR_BASE_SIGFOX_EP_LIB + (SIGFOX_ERROR_SOURCE_RF_API * ERROR_BASE_STEP)));
    goto end;
errors:
    RF_API_de_init();
    RF_API_sleep();
end:
    return status;
}
#endif

#ifdef HW2_0
/*******************************************************************/
static AT_SLAVE_status_t _CLI_lr11xx_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    LR11XX_status_t lr11xx_status = LR11XX_SUCCESS;
    LR11XX_chip_t chip = LR11XX_CHIP_NONE;
    uint8_t hw_version = 0;
    uint8_t fw_version_major = 0;
    uint8_t fw_version_minor = 0;
    // Turn radio on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_TCXO, LPTIM_DELAY_MODE_SLEEP);
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_RADIO, LPTIM_DELAY_MODE_SLEEP);
    // Read version.
    lr11xx_status = LR11XX_reset(0);
    _CLI_check_driver_status(lr11xx_status, LR11XX_SUCCESS, ERROR_BASE_LR1110);
    lr11xx_status = LR11XX_get_version(&chip, &hw_version, &fw_version_major, &fw_version_minor);
    _CLI_check_driver_status(lr11xx_status, LR11XX_SUCCESS, ERROR_BASE_LR1110);
    // Print version.
    AT_SLAVE_REPLY_ADD_STRING("LR11XX:");
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) chip, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(":0x");
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) hw_version, STRING_FORMAT_HEXADECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(":v");
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) fw_version_major, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(".");
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) fw_version_minor, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_SEND();
errors:
    // Turn radio off.
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_RADIO);
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_TCXO);
    return status;
}
#endif

#ifdef HW2_0
/*******************************************************************/
static AT_SLAVE_status_t _CLI_wifi_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    WIFI_status_t wifi_status = WIFI_SUCCESS;
    WIFI_scan_results_t scan_results;
    WIFI_access_point_t access_point_list[CLI_WIFI_SCAN_ACCESS_POINT_LIST_SIZE];
    uint32_t scan_duration_seconds = 0;
    WIFI_scan_status_t scan_status = WIFI_SCAN_SUCCESS;
    uint8_t access_point_idx = 0;
    uint8_t idx = 0;
    // Scan results.
    scan_results.access_point_list = (LR11XX_wifi_access_point_t*) access_point_list;
    scan_results.access_point_list_size = CLI_WIFI_SCAN_ACCESS_POINT_LIST_SIZE;
    // Turn radio on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_TCXO, LPTIM_DELAY_MODE_SLEEP);
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_WIFI, LPTIM_DELAY_MODE_SLEEP);
    // Perform scan.
    wifi_status = WIFI_scan(&scan_results, CLI_WIFI_SCAN_TIMEOUT_SECONDS, &scan_duration_seconds, &scan_status);
    _CLI_check_driver_status(wifi_status, WIFI_SUCCESS, ERROR_BASE_WIFI);
    // Print results.
    AT_SLAVE_REPLY_ADD_STRING("Scan status = ");
    AT_SLAVE_REPLY_ADD_INTEGER(scan_status, STRING_FORMAT_HEXADECIMAL, 1);
    AT_SLAVE_REPLY_ADD_STRING(", duration = ");
    AT_SLAVE_REPLY_ADD_INTEGER(scan_duration_seconds, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("s");
    AT_SLAVE_REPLY_SEND();
    AT_SLAVE_REPLY_ADD_STRING("Access points: ");
    AT_SLAVE_REPLY_ADD_INTEGER(scan_results.number_of_access_points_detected, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(" detected, ");
    AT_SLAVE_REPLY_ADD_INTEGER(scan_results.number_of_access_points_written, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(" written");
    AT_SLAVE_REPLY_SEND();
    for (access_point_idx = 0; access_point_idx < scan_results.number_of_access_points_written; access_point_idx++) {
        // MAC address.
        for (idx = 0; idx < LR11XX_WIFI_MAC_ADDRESS_SIZE_BYTES; idx++) {
            AT_SLAVE_REPLY_ADD_INTEGER(access_point_list[access_point_idx].mac_address[idx], STRING_FORMAT_HEXADECIMAL, 0);
            if (idx < (LR11XX_WIFI_MAC_ADDRESS_SIZE_BYTES - 1)) {
                AT_SLAVE_REPLY_ADD_STRING(":");
            }
        }
        // RSSI.
        AT_SLAVE_REPLY_ADD_STRING(" ");
        AT_SLAVE_REPLY_ADD_INTEGER((int32_t) (access_point_list[access_point_idx].rssi_dbm), STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("dBm ");
        // Signal type.
        switch (access_point_list[access_point_idx].wifi_type.signal_type) {
        case LR11XX_WIFI_SIGNAL_TYPE_B:
            AT_SLAVE_REPLY_ADD_STRING("B ");
            break;
        case LR11XX_WIFI_SIGNAL_TYPE_G:
            AT_SLAVE_REPLY_ADD_STRING("G ");
            break;
        case LR11XX_WIFI_SIGNAL_TYPE_N:
            AT_SLAVE_REPLY_ADD_STRING("N ");
            break;
        default:
            break;
        }
        // Datarate ID.
        AT_SLAVE_REPLY_ADD_STRING("(");
        AT_SLAVE_REPLY_ADD_INTEGER(access_point_list[access_point_idx].wifi_type.datarate_id, STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING(")");
        AT_SLAVE_REPLY_SEND();
    }
errors:
    // Turn radio off.
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_WIFI);
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_TCXO);
    return status;
}
#endif

/*** CLI functions ***/

/*******************************************************************/
CLI_status_t CLI_init(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    AT_SLAVE_configuration_t at_slave_config;
    uint8_t idx = 0;
    // Init context.
    cli_ctx.at_slave_process_flag = 0;
    cli_ctx.at_parser_ptr = NULL;
    // Configuration.
    at_slave_config.terminal_instance = TERMINAL_INSTANCE_CLI;
#ifndef EMBEDDED_UTILS_AT_SLAVE_BAUD_RATE
    at_slave_config.terminal_baud_rate = 9600;
#endif
#ifdef AT_SLAVE_DYNAMIC_COMMAND_TRIGGER
    at_slave_config.command_trigger_cr_enable = 1;
    at_slave_config.command_trigger_lf_enable = 0;
#endif
#ifdef AT_SLAVE_DYNAMIC_REPLY_ENDING
    at_slave_config.reply_ending_cr_enable = 1;
    at_slave_config.reply_ending_lf_enable = 1;
#endif
    at_slave_config.process_callback = &_CLI_at_slave_process_callback;
    // Init AT driver.
    at_slave_status = AT_SLAVE_INIT(&at_slave_config, &(cli_ctx.at_parser_ptr));
    AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    // Register commands.
    for (idx = 0; idx < (sizeof(CLI_COMMANDS_LIST) / sizeof(AT_SLAVE_command_t)); idx++) {
        at_slave_status = AT_SLAVE_REGISTER_COMMAND(&(CLI_COMMANDS_LIST[idx]));
        AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    }
errors:
    return status;
}

/*******************************************************************/
CLI_status_t CLI_de_init(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    uint8_t idx = 0;
    // Unregister commands.
    for (idx = 0; idx < (sizeof(CLI_COMMANDS_LIST) / sizeof(AT_SLAVE_command_t)); idx++) {
        at_slave_status = AT_SLAVE_UNREGISTER_COMMAND(&(CLI_COMMANDS_LIST[idx]));
        AT_SLAVE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_AT_SLAVE);
    }
    // Release AT driver.
    at_slave_status = AT_SLAVE_DE_INIT();
    AT_SLAVE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_AT_SLAVE);
    return status;
}

/*******************************************************************/
CLI_status_t CLI_process(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    // Check process flag.
    if (cli_ctx.at_slave_process_flag != 0) {
        // Clear flag.
        cli_ctx.at_slave_process_flag = 0;
        // Process AT driver.
        at_slave_status = AT_SLAVE_PROCESS();
        AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    }
errors:
    return status;
}

#endif /* TKFX_MODE_CLI */
