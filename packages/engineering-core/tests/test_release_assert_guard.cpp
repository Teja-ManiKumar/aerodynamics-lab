#include "lab/test_assert.hpp"

int main() {
    // Intentional failure test registered with WILL_FAIL TRUE to prove NDEBUG cannot strip assertions.
    LAB_CHECK(false && "Intentional Release assertion guard check");
    return 0;
}
