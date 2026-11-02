#ifndef LAPTOP_COMMANDS_H
#define LAPTOP_COMMANDS_H

#include <stddef.h>

/**
 * @brief Reset remembered zone settings to zero amplitude and continuous duration.
 *
 * @par Arguments
 * None.
 * @return None (void).
 * @note The default frequency is 50 Hz, clamped to the configured maximum.
 * @note Call at startup; this changes stored settings only and neither starts nor stops actual
 *   playback.
 */
void LaptopCommands_Init(void);

/**
 * @brief Validate and execute one complete comma-separated laptop command.
 *
 * @param line Writable, NUL-terminated command without CR/LF; splitting replaces commas
 *   with NUL bytes.
 * @param reply Separate writable buffer for a NUL-terminated response; NULL disables all
 *   processing.
 * @param reply_size Reply buffer capacity in bytes, including NUL; zero disables all
 *   processing.
 * @return None (void).
 * @note Call from main context. GUI zone IDs are 1-based; transducer API channel IDs are 0-based.
 * @note Supports SET_ZONE, START, STOP, START_ALL, STOP_ALL, INFO, GET_STATUS,
 *   and STATUS; amplitude is 0..100 percent (100% = 500 DAC codes).
 * @note Reports OK, ERR command, INFO,..., STATE,..., or STATUS,... through reply.
 *   Responses end in newline unless truncated.
 * @note Use at least 96 reply bytes. Invalid commands preserve settings/playback; NULL line
 *   reports ERR command.
 */
void LaptopCommands_Execute(char *line, char *reply, size_t reply_size);

#endif
