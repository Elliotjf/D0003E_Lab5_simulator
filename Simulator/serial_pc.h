#ifndef SERIAL_PC_H
#define SERIAL_PC_H

#include <stdint.h>

int serial_open_port(const char *port_name);
void serial_close_port(int fd);

int serial_send_byte(int fd, uint8_t data);
int serial_read_byte(int fd, uint8_t *data);

// wait up to timeout_ms for one byte; returns:
//  1 if byte read
//  0 if timeout
// -1 on error */
int serial_read_byte_timeout(int fd, uint8_t *data, int timeout_ms);

#endif