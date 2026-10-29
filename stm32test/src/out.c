#include <stdarg.h>
#include <stdio.h>

#include "out.h"
#include "platform.h"

void out(const char *fmt, ...)
{
    static char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    plat_write(buf, (n < (int)sizeof(buf)) ? (size_t)n : sizeof(buf) - 1);
}
