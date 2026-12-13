# JustFrame 架构契约

## 三层依赖边界

| 层级 | 目录 | 允许依赖 | 禁止依赖 |
|---|---|---|---|
| BSP 契约 | `Common/Bsp/` | 标准 C（`<stdint.h>` / `<stdbool.h>` / `<stddef.h>`） | 任何 MCU HAL、芯片宏、`Boards/`、`Robots/` |
| 共享底座 | `Common/` | 标准 C、CMSIS-DSP、`Common/Bsp/` 中性接口 | `Robots/`、具体芯片外设句柄、单车宏配置 |
| 标准板卡 | `Boards/<board>/` | `Common/Bsp/`、CubeMX 生成代码、HAL、FreeRTOS | `Robots/`、其他板卡目录 |
| 兵种应用 | `Robots/<robot>/<node>/` | `Common/`、所绑定板卡 `board_pins.h`、同兵种 `protocol/` | 其他兵种目录、其他板卡内部实现、直接操作 HAL 句柄 |

依赖关系为无环分层：`Common/Bsp` 作为唯一硬件接口真相源，由 `Boards` 实现、由 `Common` 与 `Robots` 消费。

## 命名与大小写规范

| 对象 | 风格 | 示例 |
|---|---|---|
| 模块目录 | PascalCase（硬件型号按实物大写） | `Common/Bsp/`、`Boards/DM_MC02_H723/Bsp/` |
| 源码与头文件 | `snake_case` | `bsp_can.h`、`bsp_uart.c`、`board_pins.h` |
| 函数名 | `snake_case`（以模块/层为前缀） | `bsp_can_send()`、`bsp_uart_open()`、`jf_app_init()` |
| 类型名（struct/enum/回调） | `snake_case` + `_t` | `bsp_status_t`、`bsp_can_dev_t`、`bsp_uart_rx_cb_t` |
| 枚举值、宏与保护宏 | `UPPER_SNAKE_CASE` | `BSP_OK`、`BSP_CAN_BUS_1`、`BOARD_PIN_LED_5V`、`BSP_CAN_H` |
| 文件内静态变量 | `s_` + `snake_case` | `s_uart_pool`、`s_dev_count` |
| 框架根级前缀 | 仅用于根级入口与 CMake 变量，不叠加到各层模块 | `jf_app_init()`、`jf_hal.h`、`JF_TARGET_BOARD` |

## CubeMX 与标准板卡约定

- 一块标准主控板 PCB（固定物理接口座子）对应 `Boards/` 下一个独立目录与一份 `.ioc`。
- `.ioc` 只负责芯片时钟树、引脚复用、DMA 与中断通道底座；串口波特率、校验位、CAN 经典/FD 模式等工作参数由各节点上电后经 BSP 接口二次覆写。
- FreeRTOS 任务由节点代码显式创建，不在 `.ioc` 内写死业务任务槽位。
- 禁止修改 CubeMX 生成的链接脚本（不使用自定义链接段自动注册），禁止修改 CubeMX 工具链文件塞入框架变量；板卡元数据与工具链包装独立维护在 `Boards/<board>/board.cmake` 与 `toolchain.cmake`。
- 所有自定义接入代码（如 `jf_app_init()` 弱钩子调用、定时器回调）必须留在 `USER CODE` 标记内，确保重新生成代码零冲突。

## 通信与状态约定

| 机制 | 位置 | 职责 |
|---|---|---|
| 状态邮箱 | `Common/System/TopicBus/` | 任务间高频状态快照传递，编译期枚举标识，禁止跨任务裸全局共享 |
| 离散事件 | `Common/System/EventBus/` | 低频离散通知（模式切换、故障触发、UI 重绘请求） |
| 分组监控 | `Common/System/Daemon/` | 设备心跳超时检测，支持按子系统分组判活 |
| 整机状态 | `Common/System/State/` | 汇总各子系统健康度与整机安全模式 |
| 双板协议 | `Robots/<robot>/protocol/` | 同兵种底盘与云台共用唯一协议头文件，禁止双端复制粘贴 |

## 构建与测试门禁

- `Common/`、`Boards/`、`Robots/` 一律使用显式源码清单，不使用递归 glob 静默收集源文件。
- 硬件接线、CAN ID、串口映射与超时参数通过静态 `const` 表声明式注册，不依赖特定链接器段扩展，保证代码在主机环境下直接编译测试。
- 个人本地构建配置写入不入库的 `CMakeUserPresets.json`；新增或调整兵种节点后必须运行 `python scripts/generate_cmake_presets.py` 并通过 `--check` 校验。
- 通用算法、控制律、协议解析与状态机优先在 `tests/` 编写主机单测，严格区分主机测试通过与实车验证通过。
