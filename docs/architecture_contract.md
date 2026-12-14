# JustFrame 架构契约

## 三层依赖边界

| 层级 | 目录 | 允许依赖 | 禁止依赖 |
|---|---|---|---|
| BSP 契约 | `Common/BSP/` | 标准 C（`<stdint.h>` / `<stdbool.h>` / `<stddef.h>`） | 任何 MCU HAL、芯片宏、`Board/`、`Robot/` |
| 共享底座 | `Common/` | 标准 C、CMSIS-DSP、`Common/BSP/` 中性接口 | `Robot/`、具体芯片外设句柄、单车宏配置 |
| 标准板卡 | `Board/<board>/` | `Common/BSP/`、CubeMX 生成代码、HAL、FreeRTOS | `Robot/`、其他板卡目录 |
| 兵种应用 | `Robot/<robot>/<node>/` | `Common/`、所绑定板卡 `board_cfg.h`、同兵种 `protocol/` | 其他兵种目录、其他板卡内部实现、直接操作 HAL 句柄 |

依赖关系为无环分层：`Common/BSP` 作为唯一硬件接口真相源，由 `Board` 实现、由 `Common` 与 `Robot` 消费。

## 命名与大小写规范

| 对象 | 风格 | 示例 |
|---|---|---|
| 模块目录 | 英文单词 PascalCase，缩写/型号全大写 | `Common/BSP/`、`Common/Device/IMU/BMI088/`、`Board/DM_MC02_H723/BSP/` |
| 源码与头文件 | `snake_case` | `bsp_can.h`、`bsp_uart.c`、`board_cfg.h` |
| 函数名 | `snake_case`（以模块/层为前缀） | `bsp_can_send()`、`bsp_uart_open()`、`jf_app_init()` |
| 类型名（struct/enum/回调） | `snake_case` + `_t` | `bsp_status_t`、`bsp_can_dev_t`、`bsp_uart_rx_cb_t` |
| 枚举值、宏与保护宏 | `UPPER_SNAKE_CASE` | `BSP_OK`、`BSP_CAN_BUS_1`、`BOARD_PIN_LED_5V`、`BSP_CAN_H` |
| 文件内静态变量 | `s_` + `snake_case` | `s_uart_pool`、`s_dev_count` |
| 框架根级前缀 | 仅用于根级入口与 CMake 变量，不叠加到各层模块 | `jf_app_init()`、`jf_hal.h`、`JF_TARGET_BOARD` |

## CubeMX 与标准板卡约定

- 一块标准主控板 PCB（固定物理接口座子）对应 `Board/` 下一个独立目录与一份 `.ioc`。
- `.ioc` 只负责芯片时钟树、引脚复用、DMA 与中断通道底座；串口波特率、校验位、CAN 经典/FD 模式等工作参数由各节点上电后经 BSP 接口二次覆写。
- FreeRTOS 任务由节点代码显式创建，不在 `.ioc` 内写死业务任务槽位。
- 禁止修改 CubeMX 生成的链接脚本（不使用自定义链接段自动注册），禁止修改 CubeMX 工具链文件塞入框架变量；板卡元数据与工具链包装独立维护在 `Board/<board>/board.cmake` 与 `toolchain.cmake`。
- 所有自定义接入代码（如 `jf_app_init()` 弱钩子调用、定时器回调）必须留在 `USER CODE` 标记内，确保重新生成代码零冲突。

## 通信与状态约定

| 机制 | 位置 | 职责 |
|---|---|---|
| 状态邮箱 | `Common/System/TopicBus/` | 单发布者/多订阅者无锁双缓冲状态快照，主题枚举由各兵种自定 |
| 分组监控 | `Common/System/Daemon/` | 基于注入毫秒时钟的心跳监控、子系统分组在线判定与掉线回调 |
| 离散事件 | `Common/System/EventBus/` | 低频一对多同步离散通知，事件枚举由各兵种自定 |
| 位流编解码 | `Common/Utils/bitstream.h` | 64 位与任意字节位流打包解包及编译期位宽检查 |
| 双板协议与整机状态 | `Robot/<robot>/` | 双板帧定义放 `protocol/` 单一真相源，整机安全分级与状态机按兵种定制 |

## 构建与测试门禁

- `Common/`、`Board/`、`Robot/` 一律使用显式源码清单，不使用递归 glob 静默收集源文件。
- 硬件接线、CAN ID、串口映射与超时参数通过静态 `const` 表声明式注册，不依赖特定链接器段扩展，保证代码在主机环境下直接编译测试。
- 个人本地构建配置写入不入库的 `CMakeUserPresets.json`；新增或调整兵种节点后必须运行 `python scripts/generate_cmake_presets.py` 并通过 `--check` 校验。
- 通用算法、控制律、协议解析与状态机优先在 `tests/` 编写主机单测，严格区分主机测试通过与实车验证通过。
