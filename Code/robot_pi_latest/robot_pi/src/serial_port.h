/* serial_port.h - raw, non-blocking serial port for the Uno link */
#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <stddef.h>

int serial_open(const char *port, int baud); /* returns fd, or -1 on error */
int serial_write_all(int fd, const void *buf, size_t len);
void serial_close(int fd);

#endif
