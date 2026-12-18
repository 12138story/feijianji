#include "MatrixDiagnostics.h"
#include "Assembly.h"

#include <mkl_lapacke.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace mech {
namespace {
constexpr double unavailable = std::numeric_limits<double>::quiet_NaN();
thread_local MatrixReport report{unavailable, 0};
constexpr double symmetryTolerance = 1e-10;
// 双精度下可能损失约 13 位有效数字时拒绝求解，不能据此判定精确秩。
constexpr double minRcond = 1e-13;
}

MatrixReport lastMatrixReport() { return report; }

void diagnoseReducedSystem(const ReducedSystem& system) {
    report = {unavailable, 0};
    const auto& rows = system.stiffness;
    if (rows.size() != system.rhs.size() ||
        rows.size() > static_cast<size_t>((std::numeric_limits<int>::max)()))
        throw std::invalid_argument("缩减矩阵维数不匹配或超限");
    const int n = static_cast<int>(rows.size());
    report.size = n;
    if (!n) return;

    int kd = 0;
    std::vector<double> scale(n);
    for (int i = 0; i < n; ++i) {
        if (!std::isfinite(system.rhs[i]))
            throw std::invalid_argument("方程右端载荷包含非有限数");
        for (const auto& [j, value] : rows[i]) {
            if (j < 0 || j >= n || !std::isfinite(value))
                throw std::invalid_argument("缩减矩阵条目无效");
            if (value != 0.0) kd = (std::max)(kd, std::abs(i - j));
        }
        const auto diag = rows[i].find(i);
        if (diag == rows[i].end() || diag->second <= 0.0)
            throw std::runtime_error("缩减刚度对角项缺失或非正，矩阵非正定");
        scale[i] = std::sqrt(diag->second);
    }

    // A = D^(-1/2) K D^(-1/2)。先检查两侧，再用下三角定义对称带阵。
    const auto normalized = [&](int i, int j, double v) {
        return v / (scale[i] * scale[j]);
    };
    for (int i = 0; i < n; ++i) {
        for (const auto& [j, value] : rows[i]) {
            if (i == j || value == 0.0) continue;
            const auto mirror = rows[j].find(i);
            const double a = normalized(i, j, value);
            const double b = mirror == rows[j].end() ? 0.0 : normalized(j, i, mirror->second);
            if (!std::isfinite(a) || std::abs(a - b) > symmetryTolerance)
                throw std::invalid_argument("归一化缩减刚度非有限或不对称");
        }
    }

    const int ld = kd + 1;
    std::vector<double> band;
    if (band.max_size() / ld < rows.size())
        throw std::length_error("缩减矩阵带存储超限");
    band.resize(rows.size() * ld);
    std::vector<double> sums(n, 1.0);
    for (int i = 0; i < n; ++i) {
        band[static_cast<size_t>(i) * ld] = 1.0;
        for (const auto& [j, value] : rows[i]) {
            if (j >= i || value == 0.0) continue;
            const double a = normalized(i, j, value);
            band[static_cast<size_t>(j) * ld + (i - j)] = a;
            sums[i] += std::abs(a);
            sums[j] += std::abs(a);
        }
    }
    const double norm = *std::max_element(sums.begin(), sums.end());
    const auto factor = LAPACKE_dpbtrf(LAPACK_COL_MAJOR, 'L', n, kd, band.data(), ld);
    if (factor < 0)
        throw std::runtime_error("LAPACKE_dpbtrf info=" + std::to_string(factor));
    if (factor > 0)
        throw std::runtime_error("缩减刚度奇异或非正定，Cholesky 失败位置 " + std::to_string(factor));
    double estimate = unavailable;
    const auto info = LAPACKE_dpbcon(LAPACK_COL_MAJOR, 'L', n, kd, band.data(), ld, norm, &estimate);
    if (info != 0 || !std::isfinite(estimate) || estimate < 0.0)
        throw std::runtime_error("LAPACKE_dpbcon 估计失败，info=" + std::to_string(info));
    // 单个局部病态块可能被 1 范数估计漏掉。逆阵对角元至少为对应 Cholesky 对角元平方的倒数。
    for(int i=0;i<n;++i) {
        const double pivot=band[static_cast<size_t>(i)*ld];
        estimate=std::min(estimate,pivot*pivot/norm);
    }
    report.rcond = estimate;
    if (estimate <= minRcond)
        throw std::runtime_error("归一化缩减刚度数值奇异或严重病态，估计 rcond <= 1e-13");
}

void checkMatrixDiagnostics() {
    // 测试不覆盖调用者最近一次分析的报告。
    struct Restore {
        MatrixReport saved;
        ~Restore() { report = saved; }
    } restore{lastMatrixReport()};

    constexpr int n = 256;
    ReducedSystem s;
    s.rhs.resize(n);
    s.stiffness.resize(n);
    auto& k = s.stiffness;
    // 每个块归一化后特征值为 1 ± 0.5，1 范数条件数为 3。
    for (int i = 0; i < n; i += 2) {
        k[i][i] = 1e-12;
        k[i + 1][i + 1] = 1e12;
        k[i][i + 1] = k[i + 1][i] = 0.5;
    }
    diagnoseReducedSystem(s);
    const auto result = lastMatrixReport();
    if (result.size != n || !(std::abs(result.rcond - 1.0 / 3.0) < 1e-12))
        throw std::runtime_error("归一化条件估计自检失败");

    const auto requireRejection = [&] {
        try {
            diagnoseReducedSystem(s);
        } catch (const std::runtime_error&) {
            return;
        }
        throw std::runtime_error("未检出大规模缩减矩阵秩亏或严重病态");
    };
    k[n - 2][n - 1] = k[n - 1][n - 2] = 1.0;
    requireRejection();
    k[n - 2][n - 1] = k[n - 1][n - 2] = 1.0 - 1e-14;
    requireRejection();
    if (!(lastMatrixReport().rcond > 0.0 && lastMatrixReport().rcond <= minRcond))
        throw std::runtime_error("近奇异正定矩阵条件估计自检失败");
}

}  // namespace mech
