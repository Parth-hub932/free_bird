/**
 * @file system_commands.h
 * @brief Command protocol definitions - Updated with RESET
 */

#ifndef SYSTEM_COMMANDS_H
#define SYSTEM_COMMANDS_H

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * SIMPLE SINGLE-CHARACTER COMMANDS
 ******************************************************************************/

#define CMD_CHAR_ZERO_ANGLES        'z'
#define CMD_CHAR_ZERO_ANGLES_UC     'Z'

#define CMD_CHAR_RESET              'r'
#define CMD_CHAR_RESET_UC           'R'

#define CMD_CHAR_START_STREAM       's'
#define CMD_CHAR_START_STREAM_UC    'S'

#define CMD_CHAR_PAUSE_STREAM       'p'
#define CMD_CHAR_PAUSE_STREAM_UC    'P'

#define CMD_CHAR_STATUS             '?'

#define CMD_CHAR_CALIBRATE          'c'
#define CMD_CHAR_CALIBRATE_UC       'C'

#define CMD_CHAR_HELP               'h'
#define CMD_CHAR_HELP_UC            'H'

/*******************************************************************************
 * STRING COMMANDS (for USB serial)
 ******************************************************************************/

#define CMD_STR_START               "START"
#define CMD_STR_STOP                "STOP"
#define CMD_STR_ESTOP               "ESTOP"
#define CMD_STR_RESET               "RESET"     /* ADD THIS */
#define CMD_STR_STATUS              "STATUS"

/*******************************************************************************
 * DATA PACKET FORMAT
 ******************************************************************************/

#define DATA_PACKET_START           "START"
#define DATA_PACKET_END             "END"
#define DATA_PACKET_SEPARATOR       ','
#define DATA_PACKET_TERMINATOR      "\r\n"

#define DATA_PACKET_FORMAT \
    "START,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,END\r\n"

#define DATA_PACKET_FORMAT_EXTENDED \
    "START,%lu,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%d,%d,END\r\n"

/*******************************************************************************
 * COMPLEX COMMAND PROTOCOL
 ******************************************************************************/

#define COMPLEX_CMD_PREFIX          '$'
#define COMPLEX_CMD_TERMINATOR      '\n'

#define COMPLEX_CMD_RATE            "RATE"
#define COMPLEX_CMD_BIAS            "BIAS"
#define COMPLEX_CMD_OFFSET          "OFFSET"

/*******************************************************************************
 * RESPONSE MESSAGES
 ******************************************************************************/

#define RESPONSE_OK                 "OK\r\n"
#define RESPONSE_ERROR              "ERROR\r\n"
#define RESPONSE_UNKNOWN_CMD        "UNKNOWN_CMD\r\n"

#define STATUS_REPORT_FORMAT \
    "\r\n=== STATUS REPORT ===\r\n" \
    "Uptime: %lu ms\r\n" \
    "Samples: %lu\r\n" \
    "Packets Sent: %lu\r\n" \
    "Stream: %s\r\n" \
    "System Ready: %s\r\n" \
    "=====================\r\n"

#define HELP_MESSAGE \
    "\r\n=== COMMAND HELP ===\r\n" \
    "START  - Start streaming data\r\n" \
    "STOP   - Stop streaming data\r\n" \
    "ESTOP  - Emergency stop motors\r\n" \
    "RESET  - Re-initialize system\r\n" \
    "STATUS - Print status report\r\n" \
    "M,a,b,c,d - Motor speeds\r\n" \
    "====================\r\n"

#ifdef __cplusplus
}
#endif

#endif /* SYSTEM_COMMANDS_H */
