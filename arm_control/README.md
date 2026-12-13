# arm_control 基础控制库

面向机械臂的底层控制基础库，包含三个模块：

- **PID** —— 带抗饱和（条件积分 / 钳位）的 PID 控制器
- **LowPassFilter** —— 一阶低通滤波器
- **kinematics** —— 基于 Eigen 的标准型 D-H 齐次变换 + 齐次矩阵闭式逆

---

## 目录结构

```text
arm_control/
├── CMakeLists.txt
├── include/arm/     # 公共头文件：只放声明            （菜单）
├── src/             # 实现：编进 libarm_control.a     （后厨）
├── tests/           # 单元测试：边界、断言            （质检）
└── apps/            # 演示程序                        （买家秀）
```

**为什么声明和实现要分开**：别人只 `#include` 你 `include/` 里的头文件，不用碰 `src/`。
改了 `src/` 里一行实现，使用你库的项目**不需要重新编译它们的源码**，只要重新链接。

---

## 怎么编译

```bash
cd arm_control
cmake -S . -B build
make -C build -j
```

四步里的每个参数：

| 参数 | 意思 |
|---|---|
| `-S .` | Source：源码目录是当前目录 |
| `-B build` | Build：构建产物放进 `build/`（和源码分开，方便一键清理） |
| `-C build` | 让 `make` 先 `cd` 到 `build/` 再找 Makefile |
| `-j` | 并行编译，用满所有 CPU 核心 |

编完之后 `build/` 里会有：

```text
build/libarm_control.a      # 静态库本体
build/apps/demo             # PID 演示
build/apps/eigen_demo       # 运动学演示
build/tests/test_pid
build/tests/test_lowpass
build/tests/test_kinematics
```

---

## 怎么跑演示

```bash
./build/apps/demo
./build/apps/eigen_demo
```

`demo` 打印三组抗饱和模式下的超调对比；`eigen_demo` 算一次两连杆 4×4 变换。

---

## 怎么跑测试

```bash
ctest --test-dir build --output-on-failure
```

也可以单独跑某一个：

```bash
./build/tests/test_pid
./build/tests/test_lowpass
./build/tests/test_kinematics
```

| 测试 | 覆盖什么 |
|---|---|
| `test_pid` | 纯 P、第一拍微分不冲、微分先行、双向限幅、条件积分 vs 无抗饱和、reset、`dt≤0` 守卫 |
| `test_lowpass` | `alpha = dt/(tau+dt)`、第一拍直通、递归式闭式解、稳态、3τ、reset、`tau≤0` 守卫 |
| `test_kinematics` | 两连杆末端位姿、负角度、α≠0 的三维情形、闭式逆 vs 通用逆、二次求逆 |

---

## 怎么用（最小示例）

```cpp
#include "arm/pid.hpp"
#include "arm/kinematics.hpp"
#include <cstdio>

int main() {
    // PID
    arm::PID pid(10.0, 5.0, 5.0, 20.0);          // kp, ki, kd, u_lim
    double u = pid.update(1.0, 0.0, 0.01);        // target, current, dt
    std::printf("u = %f\n", u);

    // 运动学：两连杆，标准型 D-H
    const Eigen::Matrix4d T = arm::dh(0.3, 0.0, 1.0, 0.0)
                            * arm::dh(0.7, 0.0, 1.0, 0.0);
    std::printf("末端 = (%f, %f, %f)\n", T(0,3), T(1,3), T(2,3));

    // 闭式逆
    const Eigen::Matrix4d Ti = arm::fast_inverse(T);
    
    // 两连杆正运动学：和上面 dh()*dh() 是同一个东西
    const Eigen::Matrix4d T2 = arm::fk2link(0.3, 0.7, 1.0, 1.0);
    std::printf("两连杆 = (%f, %f, %f)\n", T2(0,3), T2(1,3), T2(2,3));
}
```

输出：

```text
u = 10.000000
末端 = (1.495639, 1.136991, 0.000000)
两连杆 = (1.495639, 1.136991, 0.000000)
```

### 不用 CMake、直接用 g++ 编

```bash
g++ -std=c++17 -Iinclude -I/usr/include/eigen3 \
    your_main.cpp build/libarm_control.a -o your_main
```

> ⚠️ **`-I/usr/include/eigen3` 不能省。**
> `include/arm/kinematics.hpp` 里 `#include <Eigen/Dense>`，而 Eigen 的头文件不在默认搜索路径里。
> 走 CMake 时 `find_package(Eigen3)` 会自动把这个路径加上，裸 `g++` 则必须手写。

---

## 在别人的项目里接入

**方式 A：源码级嵌套**（最简单，把整个文件夹放进他的项目）

```cmake
add_subdirectory(arm_control)
target_link_libraries(他的目标 PRIVATE arm_control)
```

**方式 B：链接编译好的静态库**（只有 `.a` 和 `include/`）

```cmake
target_include_directories(他的目标 PRIVATE /path/to/arm_control/include)
target_link_libraries(他的目标 PRIVATE /path/to/arm_control/build/libarm_control.a)
```

> 方式 B 还要自己保证 Eigen 可用：`find_package(Eigen3 REQUIRED)` + `target_link_libraries(他的目标 PRIVATE Eigen3::Eigen)`。
> 因为 `arm_control` 是 `PUBLIC` 依赖 Eigen 的 —— 这个「传播」只在方式 A 里自动生效。

---

## API

### `arm/pid.hpp`

```cpp
namespace arm {
enum class AntiWindup { None, Clamp, Conditional };

class PID {
public:
    PID(double kp, double ki, double kd,
        double u_lim = 50.0,
        AntiWindup mode = AntiWindup::Conditional);
    void reset();
    double update(double target, double current, double dt);
};
}
```

### `arm/lowpass.hpp`

```cpp
namespace arm {
class LowPassFilter {
public:
    LowPassFilter(double tau, double dt);   // 时间常数、采样周期
    double update(double input);
    void reset();
    double alpha() const;                    // = dt/(tau+dt)
};
}
```

### `arm/kinematics.hpp`

```cpp
namespace arm {
// 标准型 D-H：T_i = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
Eigen::Matrix4d dh(double theta, double d, double a, double alpha);

// 齐次变换闭式逆：T = [R p; 0 1]  ->  T^-1 = [R^T, -R^T*p; 0 1]
Eigen::Matrix4d fast_inverse(const Eigen::Matrix4d& T);

// 两连杆平面臂正运动学：返回末端 4x4 齐次变换
// 等价于 dh(theta1, 0, L1, 0) * dh(theta2, 0, L2, 0)
Eigen::Matrix4d fk2link(double theta1, double theta2, double L1, double L2);

// 两连杆平面臂雅可比：2x2，J = d(末端位置)/d(关节角)
//   J = [[-L1·s1 - L2·s12,  -L2·s12],
//        [ L1·c1 + L2·c12,   L2·c12]]
// 行列式 det(J) = L1 * L2 * sin(theta2)
//   -> theta2 = 0 (伸直) 或 theta2 = ±pi (折返) 时 det = 0，即奇异位形：
//      末端在"沿手臂方向"上一点都动不了，求 J^-1 会把关节角放大到无穷大
Eigen::Matrix2d jacobian2link(double theta1, double theta2, double L1, double L2);
}
```
### `arm/ik.hpp`

```cpp
namespace arm {
// 数值 IK 一次求解的结果
struct IKResult {
    Eigen::Vector2d q;  // 解出来的关节角
    int iters;          // 实际迭代次数
    bool converged;     // 是否在 max_iters 内达到 tol
    double err;         // 最终末端误差 ||fk(q) - target||
};

// 两连杆数值逆运动学：阻尼最小二乘 (DLS)
// Δq = (J^T J + λ^2 I)^-1 J^T · (target - fk(q))
// λ = 0 退化为普通最小二乘；θ2 = 0 时 J^T J 奇异，必须靠 λ > 0
IKResult ik2link_dls(const Eigen::Vector2d& target, 
                     const Eigen::Vector2d& q0,
                     double L1, double L2, 
                     double lambda = 0.01, 
                     int max_iters = 200, 
                     double tol = 1e-9);

// 同上，但 λ 自适应 (Levenberg-Marquardt)：
// 误差下降就 λ/2，误差上升就 λ×2 并拒绝该步
IKResult ik2link_lm(const Eigen::Vector2d& target, 
                    const Eigen::Vector2d& q0,
                    double L1, double L2, 
                    double lambda = 0.01, 
                    int max_iters = 200, 
                    double tol = 1e-9);
}
```

**用法：**
```cpp
const arm::IKResult r = arm::ik2link_dls({0.5, 0.8}, {0.1, 0.1}, 1.0, 1.0);
if (r.converged) {
    std::printf("q = (%.6f, %.6f), %d 次迭代, 末端误差 %.2e\n", 
                r.q(0), r.q(1), r.iters, r.err);
}
```

**实测指标**（`tests/test_ik_lambda.cpp` Part A：10 个种子 × 100 组随机目标 = **1000 次求解**，
L1 = L2 = 1；目标 `r ∈ [0.1, 1.9]` 均匀、`q0 ∈ [-π, π]²` 均匀 —— **都是冷启动**；
**平均/最大迭代只统计收敛的样本**）：

| λ | 收敛率 | 平均迭代 | 最大迭代 |
| :--- | :--- | :--- | :--- |
| 0 | 91.5% | 8.3 | 134 |
| 0.0001 | 91.7% | 8.2 | 91 |
| 0.001 | 92.1% | 8.3 | 113 |
| 0.01 | 91.2% | 8.5 | 37 |
| 0.1 | 89.7% | 11.4 | 60 |
| 1.0 | 85.0% | 82.4 | 198 |
| **LM** | **100.0%** | **10.6** | **40** |

**读法：**

- **λ 从 0 扫到 0.001，收敛率纹丝不动**（91.5% → 92.1%）—— 这一段的 λ 基本没起作用。
- **λ = 0.1 开始掉，λ = 1.0 直接塌**（85.0%，平均迭代从 8.5 涨到 82.4）：阻尼太重，退化成小步爬。
- **整张表最扎眼的是 LM 那行**：同样是 10 种子 × 100 组，**100% 收敛，平均 10.6 次，最大只有 40 次**。
- **固定 λ 的天花板就在 91~92%，再调 λ 也翻不过去。** 失败的那 8% 不是 λ 选得不好 ——
  是**初始误差大时一阶线性化本身就不准**，Gauss-Newton 没有全局收敛性。**这正是 `ik2link_lm` 存在的理由。**
**对照实验：如果目标就在末端附近呢？**（同样 10 种子 × 100 组，目标固定在末端附近 0~0.02 m 内）

| 方法 | 收敛率 | 平均迭代 | 最大迭代 |
| :--- | :--- | :--- | :--- |
| DLS λ = 0.01 | 97.2% | 3.3 | 45 |
| LM | 97.3% | 2.9 | 8 |

**收敛率几乎一样**，那 2.8% 的失败已经查过原因：28 次失败里有 **23 次是 `|sin θ2| < 0.15`**
（`det(J) = L1·L2·sin θ2 → 0`，近奇异），**另外 5 次是目标点出了可达半径 2.0**，**其余 0 次**。
这两种情况换哪种算法都救不了，不是 DLS 的问题。

所以**闭环控制里不需要 LM**：每拍从当前 `q` 起步，误差天然很小。
**LM 是给一次性冷启动用的** —— 目标在附近时它也没坏处，只是没必要（最大迭代 8 对 45，尾部的差别还在）。

> **选型判据：闭环 / 增量跟踪 → `ik2link_dls`；单次冷启动、初值离目标远 → `ik2link_lm`。**
> 另外：`λ=0` **从奇异位形出发**（`θ2 = 0`，`det(J)=0`）会得到 `err = -nan`、`q = (-nan,-nan)`；
> `λ>0` 保证 `JᵀJ + λ²I` 正定，才收敛。
> **单种子 1000 组不能给 λ 排序**：二项标准误约 3%，分不出上面 91.5% 和 92.1% 的差别。

**⚠️ 反直觉的一条：目标「趋近」奇异点时，阻尼不是越大越安全。**

`tests/test_ik_lambda.cpp` Part B（目标沿 +x 轴逼近 `r = 2.0`，`q0 = (0.5, 0.5)`）：

| `r` | λ=0 | λ=0.001 | λ=0.01 | λ=0.1 | λ=1.0 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1.5 | OK 7 | OK 7 | OK 7 | **FAIL** | OK 77 |
| 1.9 | OK 7 | OK 7 | OK 7 | OK 12 | **FAIL** |
| 1.99 | OK 8 | OK 8 | OK 9 | OK 32 | **FAIL** |
| 1.999 | OK 9 | OK 10 | OK 13 | OK 184 | **FAIL** |
| 1.9999 | OK 11 | OK 11 | OK 27 | **FAIL** | **FAIL** |

**小 λ 全部通过，大 λ 反而失败。** 小 λ 只是迭代数随靠近奇异单调上升（`λ=0`：7→11），
大 λ 是每步被缩短太多，在需要更多补偿步数的地方**走不完 200 次迭代**。
`λ=0.1` 还出现了「`r=1.5` 失败、`r=1.9~1.999` 通过、`r=1.9999` 又失败」的**窄洞** —— 不是单调关系。

> **两件事别混**：从奇异位形**出发**（上一条），和**趋近**奇异点（这一条）。前者 `λ=0` 直接 `nan`，后者 `λ=0` 反而最稳。

**一个具体的坏例子**（L1 = L2 = 1，目标 (0.5, 1.0)，q0 = (0.1, 0.1)，当前末端在 (1.975, 0.298)，相距 1.6 m）：

```
  ik2link_dls(...)  -> q = (-8.4336, 29.1371)   200 次迭代仍未收敛，err = 1.59   ❌
  ik2link_lm (...)  -> q = (-12.4368, 27.0879)  13 次迭代，err = 1.08e-12        ✅
```

### 另外两个必须由调用方处理的坑

- **收敛了也不一定是你要的那组关节角**。`fk` 对每个关节都以 `2π` 为周期，
  上面 LM 给出的 `(-12.44, 27.09)` 是「对的」（FK 误差 1e-12），但远超关节限位 `±π`。
  用之前要折算到离当前 `q` 最近的等价角：
  ```cpp
  // 把 q_ref 折算到与 q 相差不超过 π 的等价角（实测：LM 给出的 (-12.44, 27.09)
  // 从 q=(0,0) 出发会折成 (0.130, 1.955)，正是那组"正常"的解）
  Eigen::Vector2d wrap_near(const Eigen::Vector2d& q_ref, const Eigen::Vector2d& q) {
      const Eigen::Vector2d d = q_ref - q;
      Eigen::Vector2d w;
      for (int i = 0; i < 2; ++i) w(i) = std::atan2(std::sin(d(i)), std::cos(d(i)));
      return q + w;
  }
  ```
  > 别写成 `.array().sin().atan2(...)` —— 那样编不过（`CwiseUnaryOp` 上没有 `atan2` 成员）。写循环最省事。
- **`ik2link_dls` 不做分支选择**：同一个末端点，两连杆有 elbow-up / elbow-down 两组解
  （`θ2` 与 `−θ2`），数值迭代**落到哪一组完全取决于 `q0`** —— 从 `(0.1, 0.1)` 出发和从
  `(0.1, -0.1)` 出发会收敛到 `θ2 ≈ +2.16` 和 `−2.16`。这不是 bug：
  数值 IK 的语义是「从 `q0` 附近找一个解」，不是「找全局最优解」。
  **要固定分支，就固定 `q0`，或者收敛后检查 `θ2` 的符号。**
  做闭环控制时尤其要注意：每拍从当前 `q` 起步天然保持分支连续，而每拍都从固定初值冷启动可能跳到另一支。

---

## 设计上的几个决定

- **`PID::update` 在 `dt <= 0` 时直接返回 `0.0`**，不做任何计算。
  否则微分项会除零得到 `inf`，再被限幅夹成一个"看起来合法"的满功率输出 —— 静默的错比崩溃更危险。
  守卫写成 `if (!(dt > 0.0))` 而不是 `if (dt <= 0.0)`，是为了挡住 `NaN`。
- **`LowPassFilter` 的构造传 `(tau, dt)` 而不是 `alpha`**。`alpha = dt/(tau+dt)` 是内部实现；
  调用方脑子里想的是「我要一个 0.1 秒的滤波器」，不是「我要 0.0909」。
- **`fast_inverse` 只对合法的齐次变换成立**（要求 `R` 是正交阵）。它比 `T.inverse()` 快一个数量级，误差也不累积。
- **`jacobian2link` 返回 2×2 而不是 4×4**。末端速度只有 `(vx, vy)` 两个分量（平面臂），关节也是 2 个，
  所以雅可比天然是 2×2。不要为了「和 `fk2link` 对齐」硬塞成 4×4 —— 那样多出来的两行恒为 0，
  `det()` 恒为 0、`inverse()` 直接报错，整个奇异位形分析就没法做了。
- **奇异位形的判定写在注释里，不在代码里挡**。`jacobian2link` 不检查 `theta2` 是否接近 0 或 ±pi，
  照样返回 `J` —— 因为「能不能用」取决于调用方要对 `J` 做什么（求逆？做零空间投影？）。
  库负责算对，调用方负责判断能不能逆。要用 `J^-1` 的人自己查 `det(J)`。
- **`ik2link_dls` 不做分支选择，也不折算 2π**（详见上面 `arm/ik.hpp` 一节的「三个坑」）。
  它的语义是「从 `q0` 附近找一个解」，不是「找全局最优的那一个」。
  选分支、折算关节角、判断是不是冷启动 —— 都是调用方的事。
