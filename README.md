# NumericalIK

一个可独立复用的 Qt/C++ 数值逆运动学库，采用加权阻尼最小二乘法求解末端位置。

## 功能

- 支持任意数量的旋转关节
- 关节偏移、初始姿态和局部旋转轴可配置
- 支持关节角度限位和求解权重
- 支持末端 TCP 偏移
- 数值雅可比，无需手工推导机器人雅可比矩阵
- 阻尼最小二乘，降低奇异点附近的数值发散
- 提供正运动学和位置逆运动学接口
- 提供可安装的 CMake Package

当前版本只约束末端位置，不约束末端朝向。

## 构建并运行 Demo

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/demo/NumericalIKDemo
```

也可以指定目标位置：

```bash
./build/demo/NumericalIKDemo 500 200 100
```

## 在其他项目中快速使用

### 方法一：直接作为子目录

把 NumericalIK 放入项目，例如：

```text
MyProject/
├── CMakeLists.txt
├── external/
│   └── NumericalIK/
└── src/
```

主项目的 `CMakeLists.txt`：

```cmake
add_subdirectory(external/NumericalIK)

target_link_libraries(MyApp PRIVATE NumericalIK::NumericalIK)
```

C++ 中：

```cpp
#include <NumericalIK/Solver.h>

NumericalIK::RobotModel model;
model.joints = {
    {{0, 100, 0}, {}, {0, 0, 1}, -180, 180, 1.0},
    {{100, 0, 0}, {}, {0, 1, 0}, -90, 90, 1.0},
};
model.endEffectorOffset = {80, 0, 0};

NumericalIK::Solver solver(model);

NumericalIK::SolveRequest request;
request.seedAnglesDeg = {0, 0};
request.targetPosition = {150, 50, 0};

const auto result = solver.solve(request);
if (result.success) {
    // result.jointAnglesDeg 是求出的关节角度。
}
```

### 方法二：安装后使用 find_package

安装：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
cmake --install build --prefix /path/to/numerical-ik-install
```

其他项目：

```cmake
find_package(NumericalIK CONFIG REQUIRED)
target_link_libraries(MyApp PRIVATE NumericalIK::NumericalIK)
```

配置时告诉 CMake 安装路径：

```bash
cmake -S . -B build \
  -DCMAKE_PREFIX_PATH=/path/to/numerical-ik-install
```

## 机器人模型参数

每个 `JointParameters` 包含：

| 参数 | 含义 |
|---|---|
| `offset` | 上一个关节原点到当前关节原点的局部偏移 |
| `initialEulerDeg` | 当前关节坐标系的静态初始姿态，单位为度 |
| `rotationAxis` | 当前关节的局部旋转轴 |
| `minimumDeg` | 最小关节角度 |
| `maximumDeg` | 最大关节角度 |
| `weight` | IK 权重，越大越优先使用，0 表示禁用 |

`RobotModel::endEffectorOffset` 表示 TCP 在最后一个关节局部坐标系中的位置。

## 求解参数

通过 `SolverOptions` 调整：

```cpp
NumericalIK::SolverOptions options;
options.maximumIterations = 160;
options.positionTolerance = 2.0;
options.derivativeStepRad = 1.0e-3;
options.damping = 8.0;
options.maximumStepRad = 0.12;

NumericalIK::Solver solver(model, options);
```

## 依赖

- CMake 3.20+
- C++17
- Qt 6 Core、Gui

## 许可证

本项目采用 [MIT License](LICENSE)。
