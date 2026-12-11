#ifndef LAPTOP_COMMANDS_H
#define LAPTOP_COMMANDS_H

#include <stddef.h>

//Reset remembered zone settings to zero amplitude and continuous duration.
void LaptopCommands_Init(void);

// Validate and execute one complete comma-separated laptop command.
void LaptopCommands_Execute(char *line, char *reply, size_t reply_size);

#endif
