# JustFrame (JF)

面向 RoboMaster 多板卡、全兵种的嵌入式电控底座。核心结构采用 **共享底座（Common） + 标准板卡（Boards） + 兵种应用（Robots）** 平级三层分离，兼顾异构双板、同车协议统一与主机单元测试。

## 目录结构

```text
JustFrame/
├── CMakeLists.txt              # 顶层编排：校验兵种节点与目标板卡，串接三层构建
├── CMakePresets.json           # 由 scripts/generate_cmake_presets.py 自动生成
├── cmake/                      # 公共构建辅助函数
├── Common/                     # 跨板、跨兵种共享底座（编译为 jf_common）
│   ├── Algorithm/              # 滤波、观测器、运动学与基础数学
│   ├── Bsp/                    # 平台无关 BSP 唯一接口契约头（纯 C，零 HAL 依赖）
│   ├── Controller/             # 通用控制律（PID / LQR / MPC / SMC / LESO / 功率）
│   ├── Device/                 # 外设纯驱动与协议解析（不含硬件接线实例）
│   ├── System/                 # TopicBus / EventBus / Daemon / DualBoard / State
│   └── Utils/                  # 工具库与芯片中立头 jf_hal.h
├── Boards/                     # 按标准主控板 PCB 隔离的 CubeMX 骨架与 BSP
│   └── DM_MC02_H723/           # 达妙 H723 标准板底座
├── Robots/                     # 按兵种聚合（同车单/双板节点与共享双板协议）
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

## 架构文档

- [架构契约与设计边界](docs/architecture_contract.md)
- [标准板卡接入规范](Boards/README.md)
- [兵种与双板节点规范](Robots/README.md)
