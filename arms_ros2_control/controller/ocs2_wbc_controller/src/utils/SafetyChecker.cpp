#include "ocs2_wbc_controller/utils/SafetyChecker.h"
#include <algorithm>

namespace ocs2_wbc_controller
{

void SafetyChecker::clamp(vector_t& solution, size_t n) const
{
    // ddq block: indices [0, n)
    for (size_t i = 0; i < n; ++i)
        solution(i) = std::clamp(solution(i), -limits_.ddq, limits_.ddq);

    // F_ee block: indices [n, n+6)  ->  force [n,n+3), torque [n+3,n+6)
    for (size_t i = 0; i < 3; ++i)
        solution(n + i) = std::clamp(solution(n + i), -limits_.force, limits_.force);
    for (size_t i = 3; i < 6; ++i)
        solution(n + i) = std::clamp(solution(n + i), -limits_.torque, limits_.torque);

    // tau block: indices [n+6, 2n+6)
    for (size_t i = 0; i < n; ++i)
        solution(n + 6 + i) = std::clamp(solution(n + 6 + i), -limits_.tau, limits_.tau);
}

} // namespace ocs2_wbc_controller
