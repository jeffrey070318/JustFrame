# 兵种应用目录（Robots）

`Robots/<robot>/` 按兵种聚合，同车的单板或异构双板节点放在同一兵种目录下，避免同车代码分散在不同板卡目录中。

## 目录布局

```text
Robots/<robot>/
├── protocol/             # 同车双板通信帧定义（基于 Common/Utils/bitstream.h，底盘与云台共享）
├── data/                 # 离线生成的模型参数与查表头文件（与逻辑源码分离）
├── chassis/              # 底盘节点
│   ├── node.cmake        # 声明本节点绑定的目标板卡 JF_TARGET_BOARD
│   ├── CMakeLists.txt    # 显式源码清单，链接 jf_common 与 JF_FIRMWARE_TARGET
│   ├── board_map.c       # 集中式静态 const 硬件接线总表（CAN/UART/超时）
│   └── Task/             # 按业务域拆分的任务与整机状态机
└── gimbal/               # 云台节点（结构同 chassis，可绑定不同板卡）
```

## `node.cmake` 最小模板

```cmake
set(JF_TARGET_BOARD "DM_MC02_H723")
set(JF_FIRMWARE_NAME "jf_balance_infantry_chassis")
```

## 应用入口约定

- 板级 `main.c` 在初始化完板载外设后调用弱钩子 `jf_app_init()`，节点只需提供强定义 `void jf_app_init(void)` 完成本车模块与任务初始化。

## UI 模块分层建议

裁判系统自定义 UI 建议拆成四组边界清晰的文件：

| 文件组 | 职责 | 更新方式 |
|---|---|---|
| 运行库 | 协议编码、CRC、30 Hz 发送调度、重绘管理 | 通用稳定代码，按需升级 |
| 布局定义 | 图元编号、页面、初始坐标与样式 | 设计器导出可直接覆盖 |
| 数据绑定 | 业务数据结构与图元属性映射 | 设计器导出可直接覆盖 |
| UI 任务 | 业务采样填表、串口发送适配、重绘触发 | 人工维护，不被导出覆盖 |

新增或重命名节点后，运行 `python scripts/generate_cmake_presets.py` 自动更新 `CMakePresets.json`。
