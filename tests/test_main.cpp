// Runs every registered test, or those whose names are given on the command
// line. Exit status is the number of tests that failed, capped at 255.

#include "check.h"

#include <cstring>

namespace check {

std::vector<Test>& registry() {
    static std::vector<Test> tests;
    return tests;
}

int& failures() {
    static int count = 0;
    return count;
}

} // namespace check

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--list") == 0) {
        for (const check::Test& t : check::registry()) std::printf("%s\n", t.name);
        return 0;
    }

    int run = 0;
    int failed = 0;
    for (const check::Test& t : check::registry()) {
        bool selected = argc <= 1;
        for (int i = 1; i < argc && !selected; i++) {
            selected = std::strcmp(argv[i], t.name) == 0;
        }
        if (!selected) continue;

        std::printf("[ RUN  ] %s\n", t.name);
        std::fflush(stdout);
        const int before = check::failures();
        try {
            t.fn();
        } catch (const check::Abort&) {
        }
        const bool ok = check::failures() == before;
        std::printf("[ %s ] %s\n", ok ? " OK " : "FAIL", t.name);
        std::fflush(stdout);
        run++;
        if (!ok) failed++;
    }

    std::printf("%d test(s) run, %d passed, %d failed\n", run, run - failed, failed);
    if (run == 0) return 1;
    return failed > 255 ? 255 : failed;
}
