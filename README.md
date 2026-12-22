# JustFrame (JF)

> Just a frame for RoboMaster.

Author：Jeffrey070318(ZhengJiafeng)

面向 RoboMaster 多板卡、全兵种的嵌入式电控底座。核心结构采用 **共享底座（Common） + 标准板卡（Board） + 兵种应用（Robot）** 平级三层分离，兼顾异构双板、同车协议统一与主机单元测试。

## 目录结构

```text
JustFrame/
├── CMakeLists.txt              # 顶层编排：校验兵种节点与目标板卡，串接三层构建
├── CMakePresets.json           # 由 scripts/generate_cmake_presets.py 自动生成
├── cmake/                      # 公共构建辅助函数
├── Common/                     # 跨板、跨兵种共享底座（编译为 jf_common）
│   ├── Algorithm/              # Mahony / VQF / Kalman / Kinematics（零 HAL/malloc 纯 C 算法与运动学）
│   ├── BSP/                    # 平台无关 BSP 唯一接口契约头（纯 C，零 HAL 依赖）
│   ├── Controller/             # PID / SMC / LESO / LQR / MPC（通用控制理论算法）
│   ├── Module/                 # Power / Shoot（跨兵种通用功能与机构策略模块）
│   ├── Debug/                  # 调试观测工具（VOFA 波形等，独立于实时控制链路）
│   ├── Device/                 # 外设纯驱动与协议解析（按大类/型号分目录，不含接线实例）
│   ├── System/                 # TopicBus / Daemon / EventBus（跨兵种运行时）
│   └── Utils/                  # 工具库（jf_hal.h、bitstream.h、math_utils.h）
├── Board/                      # 按标准主控板 PCB 隔离的硬件骨架与 BSP
│   ├── DM_MC02_H723/           # 达妙 H723 标准板底座（Cortex-M7，FDCAN）
│   ├── DJI_C_F407/             # 大疆 C 板底座（Cortex-M4F，bxCAN）
│   ├── TKX_F407/               # 立创·梁山派·天空星底座（Cortex-M4F，STM32F407VGTx）
│   ├── DJI_A_F427/             # 大疆 A 板底座（Cortex-M4F，bxCAN）
│   ├── STM32F103C8T6/          # F103 最小系统板底座（Cortex-M3）
│   └── MSPM0G3507/             # 立创天猛星 MSPM0G3507 裸机底座（Cortex-M0+）
├── Robot/                      # 按兵种聚合（同车单/双板节点与共享双板协议）
├── tests/                      # 独立主机单元测试（不依赖 MCU 工具链）
├── scripts/                    # 预设自动生成与校验脚本
└── docs/                       # 分层契约与接入规范
```

## 常用命令

生成或校验预设：

```bash
python scripts/generate_cmake_presets.py
python scripts/generate_cmake_presets.py --check
```

运行主机测试：

```bash
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests
```

构建指定兵种节点：

```bash
cmake --preset <robot>-<node>-<board>-Debug
cmake --build --preset <robot>-<node>-<board>-Debug
```

## 鸣谢
    
感谢华北理工电控开源框架，XRobot电控开源框架，湖南大学跃鹿电控开源框架给作者的启发和参考。

## 联系我：
   
QQ: 2366585227
EMAIL:Jeffrey070318@gmail.com
          2366585227@qq.com