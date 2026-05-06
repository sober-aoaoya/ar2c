#pragma once

#include <Eigen/Dense>
#include <cassert>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace ocs2_wbc_controller
{

using scalar_t    = double;
using vector_t    = Eigen::VectorXd;
using matrix_t    = Eigen::MatrixXd;
using vector3_t   = Eigen::Vector3d;
using vector6_t   = Eigen::Matrix<double, 6, 1>;
using matrix3_t   = Eigen::Matrix3d;
using matrix6_t   = Eigen::Matrix<double, 6, 6>;
using quaternion_t = Eigen::Quaterniond;

/**
 * QP Task representation:
 *   Cost (equality):   a * x = b   -> minimise ||a*x - b||^2
 *   Constraint (ineq): d * x <= f
 *
 * Ref: https://github.com/bernhardpg/quadruped_locomotion
 */
class Task
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Task() = default;

    Task(matrix_t a, vector_t b, matrix_t d, vector_t f)
        : a_(std::move(a)), d_(std::move(d)), b_(std::move(b)), f_(std::move(f))
    {}

    explicit Task(size_t numDecisionVars)
        : Task(matrix_t::Zero(0, numDecisionVars), vector_t::Zero(0),
               matrix_t::Zero(0, numDecisionVars), vector_t::Zero(0))
    {}

    Task operator+(const Task& rhs) const
    {
        return {concatenateMatrices(a_, rhs.a_), concatenateVectors(b_, rhs.b_),
                concatenateMatrices(d_, rhs.d_), concatenateVectors(f_, rhs.f_)};
    }

    Task operator*(scalar_t rhs) const
    {
        if (std::abs(rhs) < std::numeric_limits<scalar_t>::epsilon())
        {
            const size_t n = (a_.cols() > 0) ? a_.cols() : (d_.cols() > 0) ? d_.cols() : 0;
            return {matrix_t::Zero(0, n), vector_t::Zero(0),
                    matrix_t::Zero(0, n), vector_t::Zero(0)};
        }
        return {
            a_.cols() > 0 ? rhs * a_ : a_,
            b_.size() > 0 ? rhs * b_ : b_,
            d_.cols() > 0 ? rhs * d_ : d_,
            f_.size() > 0 ? rhs * f_ : f_,
        };
    }

    matrix_t a_, d_;
    vector_t b_, f_;

    static matrix_t concatenateMatrices(const matrix_t& m1, const matrix_t& m2)
    {
        if (m1.cols() <= 0) return m2;
        if (m2.cols() <= 0) return m1;
        assert(m1.cols() == m2.cols());
        matrix_t res(m1.rows() + m2.rows(), m1.cols());
        res << m1, m2;
        return res;
    }

    static vector_t concatenateVectors(const vector_t& v1, const vector_t& v2)
    {
        if (v1.size() <= 0) return v2;
        if (v2.size() <= 0) return v1;
        vector_t res(v1.size() + v2.size());
        res << v1, v2;
        return res;
    }

    void prune(scalar_t tol = scalar_t(0))
    {
        prunePair(a_, b_, tol);
        prunePair(d_, f_, tol);
    }

private:
    static void prunePair(matrix_t& M, vector_t& v, scalar_t tol)
    {
        if (M.rows() == 0)
        {
            assert(v.size() == 0);
            return;
        }
        assert(static_cast<size_t>(v.size()) == static_cast<size_t>(M.rows()));

        std::vector<int> keepRows;
        keepRows.reserve(static_cast<size_t>(M.rows()));
        for (int i = 0; i < M.rows(); ++i)
        {
            if (M.row(i).cwiseAbs().maxCoeff() > tol)
                keepRows.push_back(i);
        }
        if (static_cast<int>(keepRows.size()) == M.rows()) return;

        const int newRows = static_cast<int>(keepRows.size());
        matrix_t Mnew(newRows, M.cols());
        vector_t vnew(newRows);
        for (int k = 0; k < newRows; ++k)
        {
            Mnew.row(k) = M.row(keepRows[k]);
            vnew(k)     = v(keepRows[k]);
        }
        M = std::move(Mnew);
        v = std::move(vnew);
    }
};

} // namespace ocs2_wbc_controller
