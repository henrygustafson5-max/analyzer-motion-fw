#include "test_framework.hpp"

int main() {
    int failed_cases = 0;
    for (const auto& c : t::registry()) {
        const int before = t::failures();
        c.fn();
        const bool ok = t::failures() == before;
        if (!ok) ++failed_cases;
        std::printf("[%s] %s\n", ok ? " OK " : "FAIL", c.name);
    }
    std::printf("\n%zu tests, %d failed\n", t::registry().size(), failed_cases);
    return failed_cases == 0 ? 0 : 1;
}
