#pragma once

#include "Model.h"

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace mech {

struct FourBarNodeMotion {
    int node = 0, part = 0;
    const char* name = "";
    double x = 0, y = 0, vx = 0, vy = 0, ax = 0, ay = 0, omega = 0, alpha = 0;
};

struct FourBarPose {
    double time = 0, theta = 0;
    std::array<FourBarNodeMotion, 6> nodes;
    Model model;
};

// 驱动的角位移、角速度、角加速度；原始输入用 deg，转换后用 rad。
// angle 是相对 startTime 时初始装配的转角，初值必须为零。
struct DriveMotion { double angle = 0, velocity = 0, acceleration = 0; };
struct AppliedForce { double x = 0, y = 0, torque = 0; };
struct FourBarAppliedLoad {
    int body = 0;                       // 0=曲柄，1=连杆，2=摇杆
    std::array<double, 2> point{};       // 构件局部坐标；原始 mm，转换后 m
    bool bodyFrame = false;             // false=全局力分量，true=随构件旋转
    std::function<AppliedForce(double)> law; // 原始 N、N mm；转换后 N、N m
};

struct AdamsBodyInput {
    double massKg = 0;
    std::array<double, 3> cgGlobalMm{};     // 初始全局系中的质心位置
    std::array<double, 3> principalKgMm2{}; // 同一质心的三项主惯量，不是固定铰惯量
    std::array<double, 3> euler313Deg{};    // 主轴相对于全局系的 3-1-3 欧拉角
};

// 四杆专用的 Adams 输入；不是任意 .bin 或 .adm 的自动解析器。
struct AdamsFourBarInput {
    std::string sourceModel, sourceSha256, driveDescription, samplingSource;
    std::string nativeModelText;
    std::array<std::array<double, 3>, 4> jointsMm{}; // O,P,Q,R；须位于平行全局 XY 的同一平面
    std::array<AdamsBodyInput, 3> bodies{};
    std::array<double, 3> gravityMmS2{0, -9806.65, 0};
    std::function<DriveMotion(double)> driveDeg;
    double startTime = 0, duration = 6;
    int intervals = 120; // 输出间隔数，不是积分器内部步数
    std::vector<FourBarAppliedLoad> loads;
    // 有限元独立参数，单位已经是 SI；不冒充 Adams 刚体模型属性。
    std::array<double, 3> youngPa{2e11, 2e11, 2e11};
    std::array<double, 3> areaM2{1e-4, 1e-4, 1e-4};
    std::array<double, 3> beamInertiaM4{1e-8, 1e-8, 1e-8};
};

struct FourBarParameters {
    double ox = 0, oy = 0, px = 0, py = 0, qx = 0, qy = 0, rx = 0, ry = 0;
    std::array<double, 3> mass{}, inertia{};
    // 局部 X 沿 O->P、P->Q、R->Q，局部 Y 为各 X 逆时针转 90 度。
    std::array<std::array<double, 2>, 3> cgLocal{};
    double gx = 0, gy = 0, startTime = 0, duration = 0;
    std::array<double, 3> young{}, area{}, beamInertia{};
    int intervals = 0;
    std::function<DriveMotion(double)> drive; // 接收绝对时间 s；返回 rad、rad/s、rad/s²
    std::vector<FourBarAppliedLoad> loads;
    std::string sourceModel, sourceSha256, driveDescription, samplingSource;
    bool hasAdamsRaw = false;
    AdamsFourBarInput adamsRaw;
};

AdamsFourBarInput makeAdams01Input();
FourBarParameters convertAdamsInput(const AdamsFourBarInput& raw);
void validateFourBarParameters(const FourBarParameters& input);
FourBarParameters makeFourBarParameters();
FourBarPose makeFourBarPose(const FourBarParameters& input, int sample);
void runFourBarInputChecks();

}  // namespace mech
