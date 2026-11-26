// Tiny dependency-free unit test harness (keeps the build hermetic and the
// firmware toolchain-agnostic).
#pragma once

#include <cstdio>
#include <functional>
#include <vector>

namespace t {

struct Case {
    const char* name;
    std::function<void()> fn;
};

inline std::vector<Case>& registry() {
    static std::vector<Case> r;
    return r;
}

inline int& failures() {
    static int f = 0;
    return f;
}

struct Registrar {
    Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); }
};

}  // namespace t

#define TEST_CAT2(a, b) a##b
#define TEST_CAT(a, b) TEST_CAT2(a, b)
#define TEST(name)                                                        \
    static void name();                                                   \
    static ::t::Registrar TEST_CAT(reg_, name)(#name, &name);             \
    static void name()

#define CHECK(cond)                                                                     \
    do {                                                                                \
        if (!(cond)) {                                                                  \
            std::printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            ++::t::failures();                                                          \
        }                                                                               \
    } while (0)

#define CHECK_EQ(a, b)                                                                   \
    do {                                                                                 \
        const auto va_ = (a);                                                            \
        const auto vb_ = (b);                                                            \
        if (!(va_ == vb_)) {                                                             \
            std::printf("    FAIL %s:%d: %s == %s  (%lld vs %lld)\n", __FILE__, __LINE__, \
                        #a, #b, static_cast<long long>(va_), static_cast<long long>(vb_)); \
            ++::t::failures();                                                           \
        }                                                                                \
    } while (0)
