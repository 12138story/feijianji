> 平面多连杆、具名输入、共铰、网格、载荷与导出请以 [运行与核实](cases/README.md) 为准。四杆专用接口保留作解析校核及兼容制图。梁属性已移入各构件。



# 通用机构有限元连接与反力求解


01 原生四铰合力共 484 项通过比较，最大绝对差 `5.06114e-8 N`。该结论仅覆盖合力模长。

四杆算例的具名输入、中文节点结果及一键运行方法见 `FOURBAR_INPUT_OUTPUT.md`。

请打开 `FourBarTest.sln`，其中 `FourBarTest` 是启动工程，`RVSolverCore` 将 D 盘 `legacy_solver_snapshot` 内完整 RV 核心编译为独立静态库。完整原始目录共 47 个文件，在“原求解器源码（未修改）”中显示；原始源码和工程文件保持逐字节一致。原 `Source.cpp`、副本和废码含示例入口，不参与静态库编译；其余生产 `.cpp` 全部编译。

`RvFullSolverAdapter.cpp` 将各单元约束投影后的矩阵注册成 RV 单元，创建 `CFEMPreprocessor` 模型，调用 `CFEMSolver::SolveFEMModel(0, prep)`。RV 完成预处理映射、编号、单元装配、边界处理、静态方程求解和位移恢复。机构自由度消元、已知惯性载荷以及物理节点侧的反力恢复仍由新模块承担。详细调用关系见 `RV_SOLVER_INTEGRATION.md`。

## 已实现

- 任意节点 ID、构件 ID 和二节点单元连接表；单元注册接口允许加入其他局部自由度排列的单元。
- 平面理想铰的两侧平移自由度合并、独立转角、固定支座和规定自由度值。
- 直接装配缩减刚度与载荷，无拉格朗日乘子；在原始构件侧恢复铰链力、支反力和规定转角所需力矩。
- 平面 Euler–Bernoulli 梁的刚度及一致质量；已知刚体加速度和均匀重力形成 `M(g-a)` 等效载荷。每个 `.model` 文件代表一个当前姿态下的小弹性平衡问题。
- 独立的 `RigidBodyLoads` 适配器按质量、质心位置、质心转动惯量、质心加速度和角加速度生成节点等效载荷；可表示偏心质量，梁密度须设为零以免重复计入质量。
- 模型输入检查、缩减方程残差检查、连接端口反力不可唯一分解时拒绝输出。

当前 `frame2d` 默认由 `RvNativeBeam.cpp` 调用 RV 原生空间 Euler 梁（原注册表索引 1）计算。使用 RV 的节点、材料、实常数、单元与预处理对象，提取其全局 `ux,uy,rz` 平面子矩阵；原梁刚度公式和矩阵坐标变换均实际执行。7 种杆方向与独立解析梁核对通过。原代码的混合正负方向局部轴问题通过新增文件中的反射坐标适配规避，详见 `RV_SOLVER_INTEGRATION.md`。`Elements.cpp` 中的解析梁保留作独立验算；原静态梁未提供的一致质量由附加模块提供，四杆默认使用指定质心惯量载荷。

## 构建与运行

本机使用 Visual Studio 2022 和 Intel oneMKL。运行以下 PowerShell 命令会构建独立工程，并执行验证：

```powershell
& 'D:\Workspace\fourbar_model\mechanism_fem\run.ps1'
```

运行外部模型文件：

```powershell
& 'D:\Workspace\fourbar_model\mechanism_fem\run.ps1' 'D:\Workspace\fourbar_model\mechanism_fem\examples\fourbar.model'
```

模型文件可包含以下记录，字段以空格分隔、`#` 后是注释：

```text
node ID part x y
frame2d ID part node1 node2 E A I density
element ID part type nodeCount node1 ... nodeN name=value ...
pin ID part1 node1 part2 node2
support ID part node [ux uy rz]
fix ID part node ux|uy|rz value
load part node ux|uy|rz value
acc part node ux|uy|rz value
gravity gx gy
rigidbody part nodeA nodeB mass cgX cgY inertiaZ accelerationX accelerationY angularAcceleration
```

`support` 不写自由度时固定 `ux,uy`；`acc` 是已知刚体加速度，必须写在其 `node` 记录之后。输出的反力是**连接对该端口构件的力或力矩**，以全局 `x,y` 和逆时针 `rz` 为正。输入需统一单位，示例采用 SI。`examples/fourbar.model` 是数学验收数据，不是飞剪设备的真实质量、截面或载荷。

`rigidbody` 是单个姿态的已知刚体惯性输入。`nodeA,nodeB` 只用于把质心合力及惯性力矩分配到构件端部；质心可偏离两点连线。它不会求解机构运动，因而每个姿态仍需由运动学计算或外部轨迹给出质心加速度与角加速度。

通用 `element` 记录将参数以名称传给单元适配器。现有 `frame2d` 需 `E`、`A`、`I`，可选 `density`；新增其他单元类型时注册适配器即可，无需改变模型文件解析器或装配器。见 `examples/generic_element.model`。

## 逐姿态示例

`generate_fourbar_sweep.py` 只是四杆工况数据生成器；通用有限元源码不含四杆几何闭合公式。脚本使用标准 Python 库，生成姿态模型与 `manifest.txt`：

```powershell
python 'D:\Workspace\fourbar_model\mechanism_fem\generate_fourbar_sweep.py' --out 'D:\Workspace\fourbar_model\mechanism_fem\build\sweep_demo' --count 13
& 'D:\Workspace\fourbar_model\mechanism_fem\run.ps1' 'D:\Workspace\fourbar_model\mechanism_fem\build\sweep_demo\manifest.txt' -Batch > 'D:\Workspace\fourbar_model\mechanism_fem\build\sweep_demo\reactions.csv'
python 'D:\Workspace\fourbar_model\mechanism_fem\validate_sweep.py' 'D:\Workspace\fourbar_model\mechanism_fem\build\sweep_demo\manifest.txt' 'D:\Workspace\fourbar_model\mechanism_fem\build\sweep_demo\reactions.csv'
```

通用示例生成器仍假设每根杆质量均匀分布。项目实际模型若有刀架、配重和其他外载，应在输入适配器中加入对应质量项与载荷，并独立核对质量、质心、转动惯量和运动轨迹。当前逐姿态方法没有弹性振动历史，也没有弹性变形对机构运动的反馈。

## 扩展位置

- 新单元：在 `ElementRegistry` 注册新工厂，返回局部自由度、刚度、等效载荷和可选质量；`tests.cpp` 的 `springux` 是最小示例。
- 新拓扑：只改 `.model` 的节点、单元、连接清单；`examples/twolink.model` 是非四杆验证。
- 新连接类型：在 `Constraints` 中生成关系，在 `Reactions` 中声明端口输出分量；纯相等关系仍可直接共用未知量。
- 一般线性多点约束：在新文件中扩展为稀疏 `q=Tz+q0`，相应调整缩减装配；现版本会拒绝未支持的连接类型。







