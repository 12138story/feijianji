#include "AdamsModel.h"

namespace adams {
SimulationSettings makeSimulationSettings() {
    SimulationSettings 仿真设置;
    // 对应 Adams 仿真时段和输出步数；本组数据依据随附的121点反力表。
    仿真设置.START_TIME      = 0.0; // 开始时间，s；初始模型几何对应此时刻
    仿真设置.END_TIME        = 6.0; // 结束时间，s；必须大于开始时间
    仿真设置.NUMBER_OF_STEPS = 120; // 均匀输出间隔数；点数=间隔数+1，当前步长(6-0)/120=0.05 s；不是内部积分步数
    return 仿真设置;
}
} // namespace adams
