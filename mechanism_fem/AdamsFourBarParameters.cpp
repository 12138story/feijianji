#include "AdamsProjectAdapter.h"

namespace mech {


// 内部入口；参数填写请打开独立 AdamsParameters 工程。
AdamsFourBarInput makeAdams01Input() {
    auto input=prepareAdamsModel(adams::makeModel(),adams::makeSimulationSettings());

    return input;
}
// 唯一生产参数入口：只读取独立 Adams 参数工程。
FourBarParameters makeFourBarParameters() {
    return convertAdamsInput(makeAdams01Input());
}
} // namespace mech
