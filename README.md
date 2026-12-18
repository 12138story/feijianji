# 飞剪机平面机构分析

当前工程为 C++17 平面连杆机构运动学与逐姿态有限元平衡分析程序，支持具名工况、自动梁网格、多端口转动铰、时程外载及结果校核。

## 使用

1. 打开 `mechanism_fem/FourBarTest.sln`，选择 Release、x64，以 FourBarTest 为启动项目。
2. 在 `mechanism_fem/CaseManager.cpp` 将所需工况设为 true，可同时选择多个案例。
3. 案例参数在 `mechanism_fem/cases/` 中填写，保存后构建并运行。

当前构建脚本依赖 Windows、Visual Studio 2022 Professional（v143）、Intel oneMKL。本仓库保留现有本机工具路径，换电脑需调整工程、脚本中的 VS/MKL 路径。

```powershell
# 按 CaseManager.cpp 计算已选工况
& .\mechanism_fem\run_fourbar_comparison.ps1
# 通用运动学、六杆、载荷和矩阵专项自检
& .\mechanism_fem\run_fourbar_comparison.ps1 -SelfTest
# 原生梁、约束、共铰及有限元单元测试
& .\mechanism_fem\run.ps1
```

## 目录

- `mechanism_fem/AdamsParameters/` 保留 Adams 属性定义及 C++ 默认参数。
- `mechanism_fem/cases/` 包括 fourbar_01、fourbar_02、带载四杆和六杆示例。
- `mechanism_fem/data/` 保存案例原始模型、原生参数导出与参考数据。
- `mechanism_fem/legacy_solver_snapshot/` 为原始 RV 求解器快照。扩展代码位于其外部。
- `mechanism_fem/MatrixDiagnostics.cpp` 实现 RV 外部矩阵诊断。
- `mechanism_fem/PlotDataExport.cpp` 自动生成 Origin 制图表。

结果在本地 build 目录，源仓库不包含构建缓存或运行产物。每次运行产生独立目录，Origin制图子目录按物理量组织时间表。

## 数据与验证范围

- fourbar_01 参数来自用户提供的 Adams 原始模型，原生合力表覆盖121个时刻、484个数值。
- fourbar_02 参数经过 Adams/View 原生导出。随附361点参考CSV属于历史数学计算序列，不能据此宣称原生 Adams 求解对照。
- 梁 E/A/I、六杆和带载演示值均为验证示例，实机应用须输入真实截面和载荷。
- 当前为已知刚体运动下的小弹性逐姿态平衡，未实现完整柔性瞬态或应力分析。
- 当前运动学限平面理想转动副，有限元驱动限机架与活动构件之间的转动驱动，多铰点梁自动连接需按实物核实。

详见 [案例与数据核实](mechanism_fem/cases/README.md)、[Origin制图说明](mechanism_fem/Origin制图说明.md) 和 [双案例验证记录](mechanism_fem/双Adams案例核验.md)。
