#pragma once

#include <ocs2_wbc_controller/wbc/Task.h>
#include <ocs2_wbc_controller/control/WbcParams.h>

namespace ocs2_wbc_controller
{

/**
 * Applies per-component clamping to the WBC solution.
 *
 * x = [ddq(n), F_ee(6), tau(n)]
 */
class SafetyChecker
{
public:
    explicit SafetyChecker(const WbcLimits& limits) : limits_(limits) {}

    /**
     * Clamp WBC solution in-place.
     * @param solution  [ddq(n), F_ee(6), tau(n)]
     * @param n         arm DOF
     */
    void clamp(vector_t& solution, size_t n) const;

private:
    WbcLimits limits_;
};

} // namespace ocs2_wbc_controller
