/*
 * Llamadas al sistema que newlib necesita. Solo _sbrk hace algo de verdad:
 * el heap va desde el final de .bss hasta el límite de la pila (ver el
 * linker script). La salida no usa stdio sino out.c.
 */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>

#include "platform.h"

extern uint8_t end, __stack_limit;

static uint8_t *heap_brk = &end;

void *_sbrk(ptrdiff_t incr);
int _write(int fd, const char *buf, int len);
int _read(int fd, char *buf, int len);
int _close(int fd);
int _fstat(int fd, struct stat *st);
int _isatty(int fd);
int _lseek(int fd, int off, int whence);
void _exit(int code);
int _kill(int pid, int sig);
int _getpid(void);

void *_sbrk(ptrdiff_t incr)
{
    if (heap_brk + incr > &__stack_limit) {
        errno = ENOMEM;
        return (void *)-1;
    }
    uint8_t *prev = heap_brk;
    heap_brk += incr;
    return prev;
}

size_t plat_heap_free(void)
{
    return (size_t)(&__stack_limit - heap_brk);
}

int _write(int fd, const char *buf, int len)
{
    (void)fd;
    plat_write(buf, (size_t)len);
    return len;
}

int _read(int fd, char *buf, int len)
{
    (void)fd;
    (void)buf;
    (void)len;
    return 0;
}

int _close(int fd)
{
    (void)fd;
    return -1;
}

int _fstat(int fd, struct stat *st)
{
    (void)fd;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int fd)
{
    (void)fd;
    return 1;
}

int _lseek(int fd, int off, int whence)
{
    (void)fd;
    (void)off;
    (void)whence;
    return 0;
}

void _exit(int code)
{
    plat_done(code == 0);
    for (;;) {
    }
}

int _kill(int pid, int sig)
{
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

int _getpid(void)
{
    return 1;
}
