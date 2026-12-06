#pragma once

#include <cstdio>
#include <cstdlib>

// Always-active test assertion macro (never disabled even in Release / -DNDEBUG builds).
#define LAB_CHECK(cond)                                                                             \
    do {                                                                                            \
        if (!(cond)) {                                                                              \
            std::fprintf(stderr, "LAB_CHECK FAILED: %s (%s:%d)\n", #cond, __FILE__, __LINE__);     \
            std::fflush(stderr);                                                                    \
            std::exit(1);                                                                           \
        }                                                                                           \
    } while (0)

#define LAB_CHECK_MSG(cond, msg)                                                                    \
    do {                                                                                            \
        if (!(cond)) {                                                                              \
            std::fprintf(stderr, "LAB_CHECK FAILED: %s | %s (%s:%d)\n", #cond, (msg), __FILE__,     \
                         __LINE__);                                                                 \
            std::fflush(stderr);                                                                    \
            std::exit(1);                                                                           \
        }                                                                                           \
    } while (0)
