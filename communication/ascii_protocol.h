#ifndef __ASCII_PROTOCOL_H
#define __ASCII_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define MAX_LINE_LENGTH 256

void ASCII_protocol_parse_stream(const uint8_t* buffer, size_t len);
void ASCII_protocol_process_line(const uint8_t* buffer, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* __ASCII_PROTOCOL_H */

