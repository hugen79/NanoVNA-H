#ifndef HOST_STUB_CHPRINTF_H
#define HOST_STUB_CHPRINTF_H

#include "ch.h"
#include <stdarg.h>

int chvprintf(BaseSequentialStream *chp, const char *fmt, va_list ap);
int chsnprintf(char *str, size_t size, const char *fmt, ...);

#endif
