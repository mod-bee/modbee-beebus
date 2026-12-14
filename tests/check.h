#pragma once

// The smallest test runner that does the job: a test is a function registered
// by name, a CHECK that fails records where and carries on, and REQUIRE stops
// the test. No framework to fetch, so the tests build wherever the library
// does.

#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace check {

struct Test {
    const char* name;
    void (*fn)();
};

std::vector<Test>& registry();
int& failures();

struct Registrar {
    Registrar(const char* name, void (*fn)()) { registry().push_back(Test{name, fn}); }
};

// Thrown by REQUIRE only, and caught by the runner, so a test that cannot go
// on stops without taking the others with it.
struct Abort {};

} // namespace check

#define BB_TEST(name)                                                      \
    static void name();                                                    \
    static ::check::Registrar name##_registrar(#name, &name);              \
    static void name()

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ::check::failures()++;                                         \
        }                                                                  \
    } while (0)

#define CHECK_EQ(a, b)                                                     \
    do {                                                                   \
        const auto va_ = (a);                                              \
        const auto vb_ = (b);                                              \
        if (!(va_ == vb_)) {                                               \
            std::printf("  FAILED %s:%d: %s == %s (%lld vs %lld)\n",       \
                        __FILE__, __LINE__, #a, #b, (long long)va_,         \
                        (long long)vb_);                                   \
            ::check::failures()++;                                         \
        }                                                                  \
    } while (0)

#define REQUIRE(cond)                                                      \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("  FAILED %s:%d: %s (stopping this test)\n",       \
                        __FILE__, __LINE__, #cond);                        \
            ::check::failures()++;                                         \
            throw ::check::Abort();                                        \
        }                                                                  \
    } while (0)

// Measurements a test reports, printed beside its result.
#define NOTE(...)                                                          \
    do {                                                                   \
        std::printf("  note: ");                                           \
        std::printf(__VA_ARGS__);                                          \
        std::printf("\n");                                                 \
    } while (0)
