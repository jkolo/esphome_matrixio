#pragma once
#include <cstdio>
#include <cstdlib>

inline int failures = 0;
#define CHECK(condition, ...) \
  do { \
    if (!(condition)) { \
      failures++; \
      std::printf("FAIL %s:%d: ", __FILE_NAME__, __LINE__); \
      std::printf(__VA_ARGS__); \
      std::printf("\n"); \
    } \
  } while (0)

inline int report(const char *name) {
  std::printf("%s: %s\n", name, failures == 0 ? "ok" : "FAILED");
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
