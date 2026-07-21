#pragma once

// Common macros for the epinephrine framework.

#include <cassert>
#include <cstdio>

#define EPH_ASSERT(x) assert(x)
#define EPH_ASSERT_MSG(x, msg) assert((x) && (msg))
#define EPH_ASSERT_FAIL() assert(false)
#define EPH_ASSERT_FAIL_MSG(msg) assert(false && (msg))
#define EPH_INLINE inline
#define EPH_UNUSED(x) x

#if defined(_DEBUG) || defined(EPH_ENABLE_LOGGING)
  #define EPH_LOG(...) std::printf(__VA_ARGS__)
#else
  #define EPH_LOG(...) ((void)0)
#endif
