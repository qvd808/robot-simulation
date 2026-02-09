#ifndef LOGGING_H
#define LOGGING_H

#include <stdio.h>

#define LOG(msg) printf("LOG: %s\n", msg)
#define LOGh(val) printf("LOG: %f\n", (double)val)

#endif // LOGGING_H
