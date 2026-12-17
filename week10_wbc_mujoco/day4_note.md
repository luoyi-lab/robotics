今天是纯工程任务 目标是把昨天在 Python 里用 cvxpy 跑通的 WBC QP 求解器：
1. 用 C++ 重写核心动力学函数 M、g、C·q̇、J̇q̇ 等（函数推导见 day3_note.md）
2. 用 OSQP 在 C++ 里面解 QP 问题
3. 用 pybind11 暴露成 Python 模块 arm_wbc
4. 和昨天 cvxpy 的结果对账，跑通 CTest

pybind11 是一个工具，负责在 C++ 和 Python 之间建立接口。
用 pybind11 把 C++ 函数封装成 Python 模块，Python 里就能像调用普通函数一样调用它。

CTest 是 CMake 自带的测试运行工具（命令行程序），专门用来一键跑完你项目里的所有单元测试，并统计通过率

---

# 第零部分 把昨天的 WBC QP 翻译成 C++ 调用 OSQP 的形式 —— 什么是 CSC 格式、为什么只读上三角

OSQP 的标准形是：
```
min  ½ xᵀ P x + qᵀ x        s.t.  l ≤ A x ≤ u
```
- x 是优化变量，今天是两关节力矩向量 `τ = [τ1, τ2]ᵀ`
- P：对称正定（半正定）矩阵，描述二次项。**OSQP 要求 P 只存上三角**
- q：一次项向量
- A：约束矩阵，把变量线性组合起来
- l, u：约束的上下界向量。每个分量可以给不同边界

若只约束 x ≥ 1，写 `A=1, l=1, u=+∞`；若是等式约束 x=1，写 `l=u=1`。

今天约束是 −τmax ≤ τ ≤ τmax，所以
```
A = I2（单位矩阵），l = [−τmax, −τmax]ᵀ，u = [τmax, τmax]ᵀ

[ −τmax ]          [ 1   0 ] [τ1]          [ τmax ]
[ −τmax ]   ≤      [ 0   1 ] [τ2]   ≤      [ τmax ]
```

昨天的目标函数：`min ‖Bτ − c‖² + ε‖τ‖²`，其中

```
B = J·M⁻¹,    c = a_des − J̇q̇ + J·M⁻¹·h
```

展开：
```
‖Bτ − c‖² + ε‖τ‖²  =  τᵀ(BᵀB + εI)τ − 2cᵀBτ + 常数

⇒  P = 2·(BᵀB + εI)         q = −2·Bᵀc
   约束：A = I,  l = −tau_max,  u = tau_max
```

**CSC（compressed sparse column）格式**：按列存，三个数组

```
P = [[p00, p01],
     [p01, p11]]          ← OSQP 只读上三角

P_p = {0, 1, 3}   每一列非零元素的起始下标，最后补一个总非零数作为结束
P_i = {0, 0, 1}   每个非零元素的行索引
P_x = {p00, p01, p11}   非零值，按列顺序排

A_p = {0, 1, 2}   A_i = {0, 1}   A_x = {1, 1}        // A = I
```

---

# 第一部分 C++ 头文件 `include/arm/wbc.hpp`

```cpp
#pragma once
#include <Eigen/Dense>

namespace arm {

struct WBCResult {
    Eigen::Vector2d tau;
    bool ok;                 // 求解成功没有 —— 失败不能返回 0 充数
};

// 四个动力学函数（参数全部显式传进来，不写死）
Eigen::Matrix2d mass_matrix2link(const Eigen::Vector2d& q,
                                 double L1, double L2, double m1, double m2,
                                 double r1, double r2, double I1, double I2);
Eigen::Vector2d gravity2link(const Eigen::Vector2d& q, ...);
Eigen::Vector2d coriolis2link(const Eigen::Vector2d& q, const Eigen::Vector2d& qd, ...);
Eigen::Vector2d jdot_qd2link(const Eigen::Vector2d& q, const Eigen::Vector2d& qd, ...);

WBCResult wbc_solve(const Eigen::Vector2d& q,
                    const Eigen::Vector2d& qd,
                    const Eigen::Vector2d& a_des,
                    double tau_max = 50.0,
                    double eps = 1e-8);
}
```

**两个要点**

1. **参数要真的用上** —— 第一版把参数写成匿名 `double, double, ...` 但函数体里用的是 `static` 常量，
   传 `L1=2.0` 也还是按 `1.0` 算。`-Wall -Wextra` 的 `-Wunused-parameter` 会抓它。
   改完后 `L2` 真的用不到（质量矩阵/重力只通过质心距离 `r2` 依赖第二根杆）→ `(void)L2;`。
2. **`ok` 字段** —— 求解失败要能看出来（W9 的「静默失败」教训）。

---

# 第二部分 C++ 源文件 `src/wbc.cpp`

## 2.1 四个动力学函数（公式照 day3_note）

```cpp
Eigen::Matrix2d mass_matrix2link(...) {
    const double c2 = std::cos(q(1));
    const double M11 = I1 + I2 + m1*r1*r1 + m2*(L1*L1 + r2*r2 + 2.0*L1*r2*c2);
    const double M12 = I2 + m2*(r2*r2 + L1*r2*c2);
    const double M22 = I2 + m2*r2*r2;
    ...
}
```
另外三个同样：`gravity2link` / `coriolis2link` / `jdot_qd2link`。
雅可比直接复用 `kinematics.hpp` 的 `jacobian2link`。

## 2.2 OSQP 1.0 的调用

```cpp
OSQPSettings* settings = OSQPSettings_new();   // 堆上分配，顺手设好默认值
settings->eps_abs = 1e-10;
settings->eps_rel = 1e-10;
settings->verbose = 0;

OSQPSolver* solver = nullptr;
osqp_setup(&solver, &P, qvec.data(), &A, l, u, 2, 2, settings);
osqp_solve(solver);
bool ok = (solver->info->status_val == OSQP_SOLVED);
tau << solver->solution->x[0], solver->solution->x[1];

osqp_cleanup(solver);
OSQPSettings_free(settings);
```

## 2.3 ⚠️ 坑 1：装的是 OSQP **1.0**，不是网上教程写的 0.6

| 0.6（很多示例还是这个） | 1.0（我们装的） |
| :--- | :--- |
| `OSQPWorkspace* work` | `OSQPSolver* solver` |
| `OSQPSettings settings; osqp_set_default_settings(&settings);` | `OSQPSettings* s = OSQPSettings_new();` |
| `settings.eps_abs = ...` | `settings->eps_abs = ...` |
| `osqp_setup(&work, ...)` | `osqp_setup(&solver, ...)` |
| `work->info` / `work->solution` | `solver->info` / `solver->solution` |
| `osqp_cleanup(work)` | `osqp_cleanup(solver); OSQPSettings_free(settings);` |

**一开始 6 个编译错误全是这一件事**：`cannot convert OSQPWorkspace** to OSQPSolver**`。

## 2.4 ⚠️ 坑 2：`OSQPCscMatrix` 的 `owned` 字段

`OSQPCscMatrix` 有 8 个字段：`m n p i x nzmax nz owned`。
手填结构体时只填了 7 个，`owned` 没初始化 —— 要显式写：

```cpp
m.owned = 0;   // 数组是外面传进来的，OSQP 不要替我们 free
```

## 2.5 ⚠️ 坑 3：`eps_abs` 默认 1e-3 太粗

```
默认设置              → tau = [13.70584299, 1.38548008]   差 cvxpy 1.775e-5  ✗
eps_abs=eps_rel=1e-10 → tau = [13.70586074, 1.38548307]   和 cvxpy 完全一致 ✓
```

**不设这两行过不了「< 1e-6」的验证线。**

---

# 第三部分 CMake 接入

## 3.1 查找并链接 OSQP

```cmake
list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")   # OSQP 装在 ~/.local，不是 /usr/local
find_package(osqp REQUIRED)
target_link_libraries(arm_control PUBLIC Eigen3::Eigen osqp::osqp)
```

⚠️ **坑 4：头文件路径** —— osqp 的 CMake config 把 include 目录设成了 `~/.local/include/osqp`，
所以源码里要写 **`#include "osqp.h"`**，不能写 `<osqp/osqp.h>`。

⚠️ **坑 5：`add_library(arm_control STATIC …)` 写了两遍** ——
CMake 报 `cannot create target "arm_control" because another target with the same name already exists`。
删掉重复那块，把 `src/wbc.cpp` 加进第一块的源文件列表。

## 3.2 加测试

```cmake
add_executable(test_wbc tests/test_wbc.cpp)
target_link_libraries(test_wbc PRIVATE arm_control)
set_target_properties(test_wbc PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests)
add_test(NAME test_wbc COMMAND test_wbc)
```

`tests/test_wbc.cpp`：4 组、**23 条断言**

| 组 | 内容 | 条数 |
| :--- | :--- | ---: |
| Test 1 | 四个动力学函数（M / g / C·qd / Jdot·qd） | 9 |
| Test 2 | 静态 QP vs cvxpy（qd = 0） | 3 |
| Test 3 | 收紧 τ_max（10 / 5 / 2） | 6 |
| Test 4 | 动态（qd = (1.3, −0.8)） | 5 |

---

# 第四部分 pybind11 暴露回 Python

## 4.1 `arm_control/python_bindings.cpp`

```cpp
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>        // 必须：Eigen::Vector2d 自动转换
#include "arm/wbc.hpp"

PYBIND11_MODULE(arm_wbc, m) {
    m.def("wbc_solve", [](const Eigen::Vector2d& q, const Eigen::Vector2d& qd,
                          const Eigen::Vector2d& a_des,
                          double tau_max, double eps) {
        auto r = arm::wbc_solve(q, qd, a_des, tau_max, eps);
        return py::make_tuple(r.tau, r.ok);
    },
    py::arg("q"), py::arg("qd"), py::arg("a_des"),
    py::arg("tau_max") = 50.0, py::arg("eps") = 1e-8);
}
```

## 4.2 CMake 加 pybind11 模块

pybind11 是用 uv 装在 venv 里的 → 用一句 `execute_process` 问 venv 的 python 它在哪：

```cmake
execute_process(COMMAND $ENV{HOME}/pybullet-env/bin/python -m pybind11 --cmakedir
                OUTPUT_VARIABLE PYBIND11_CMAKE_DIR OUTPUT_STRIP_TRAILING_WHITESPACE)
list(APPEND CMAKE_PREFIX_PATH "${PYBIND11_CMAKE_DIR}")

set(PYBIND11_FINDPYTHON ON)
set(Python_EXECUTABLE $ENV{HOME}/pybullet-env/bin/python)
find_package(pybind11 REQUIRED)
pybind11_add_module(arm_wbc python_bindings.cpp)
target_link_libraries(arm_wbc PRIVATE arm_control)
```

⚠️ **坑 6：pybind11 默认会去找系统的 `/usr/bin/python3`（3.14），不是 venv 的 3.11**
→ 编出来的 `.so` 是 `cpython-314`，venv 的 python 3.11 import 不了。
必须 `set(PYBIND11_FINDPYTHON ON)` + `set(Python_EXECUTABLE …venv/bin/python)`。
改完显示 `Found Python: …/pybullet-env/bin/python (3.11.17)`，产物 `arm_wbc.cpython-311-….so`。

## 4.3 Python 里面验证

```python
import sys; sys.path.insert(0, 'build')
import arm_wbc, numpy as np
t, ok = arm_wbc.wbc_solve(np.array([0.5,0.7]), np.array([0.,0.]), np.array([1.0,-0.5]))
# ok=True  tau=[13.70586074  1.38548307]
```

---

# 总结
四步：
① C++ 重写动力学   M(q)、g(q)、C·q̇、J̇q̇  →  wbc.hpp / wbc.cpp
② C++ 里解 QP      OSQP（严格按 1.0 的 API）
③ CMake 接入       find_package(osqp) + test_wbc 注册到 ctest
④ pybind11         暴露成 Python 模块 arm_wbc
## 结果


| 检查 | 结果 |
| :--- | :--- |
| `cmake --build build` | 通过，0 warning（`-Wall -Wextra`） |
| `ctest` | **6/6 passed**（新增 `test_wbc`） |
| C++ 解 vs cvxpy 解 | **< 1e-6** |
| `import arm_wbc` | ✓ 结果和 cvxpy 一致 |

## 今天踩的 6 个坑

| # | 坑 | 解法 |
|---|---|---|
| 1 | OSQP 1.0 ≠ 0.6 的 API（`OSQPWorkspace` → `OSQPSolver`） | 按 1.0 的 API 重写调用 |
| 2 | `OSQPCscMatrix` 的 `owned` 字段没初始化 | `m.owned = 0;` |
| 3 | `eps_abs` 默认 1e-3 → 差 1.8e-5 | `eps_abs = eps_rel = 1e-10` |
| 4 | `#include <osqp/osqp.h>` 找不到 | osqp 的 include 路径就是 `…/include/osqp` → 写 `"osqp.h"` |
| 5 | `add_library(arm_control …)` 写了两遍 | 删重复，`wbc.cpp` 加进第一块 |
| 6 | pybind11 找的是系统 python 3.14 | `PYBIND11_FINDPYTHON ON` + `Python_EXECUTABLE=venv` |

> 6 个里有 5 个是「**环境/接口和教程不一样**」，不是算法错——**工程任务就是这样，
> 时间花在让代码「跑起来」上，不是花在想公式上。**
