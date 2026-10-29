/*
 * Salida con formato por la UART (o stdout en la PC), sin stdio ni buffers
 * en el heap.
 */
#ifndef OUT_H
#define OUT_H

void out(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* OUT_H */
