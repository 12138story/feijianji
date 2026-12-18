#pragma once

namespace mech {

struct ReducedSystem;
struct MatrixReport {
    double rcond;
    int size;
};

// 当前线程最近一次外部预检，非 RV 内部状态。未估计时 rcond 为 NaN。
MatrixReport lastMatrixReport();
void diagnoseReducedSystem(const ReducedSystem& system);
void checkMatrixDiagnostics();

}  // namespace mech
