# 标准板卡目录（Board）

`Board/<board>/` 按标准化主控板 PCB 划分（例如 `DM_MC02_H723`、`DJI_C_F407`），每个目录自包含一份完整 CubeMX 工程、板级 BSP 实现（`BSP/bsp_*.c`）与可选板载资源别名头（`BSP/board_cfg.h`）。

所有板卡共同实现 [Common/BSP/](../Common/BSP) 中唯一的平台无关 C 接口头文件，避免多板各自维护头文件副本导致签名漂移。

## 目录布局

```text
Board/<board>/
├── board.cmake           # 声明 JF_BOARD_TOOLCHAIN（相对本目录的工具链路径）
├── toolchain.cmake       # 薄包装工具链，修正相对链接脚本路径，避免修改 CubeMX 生成文件
├── CMakeLists.txt        # 导入 stm32cubemx，挂接板级 BSP 实现并导出 jf_board_iface
├── BSP/                  # 板级外设实现（bsp_*.c）与板载资源别名 board_cfg.h
├── Core/                 # CubeMX 生成
├── Drivers/              # HAL / CMSIS
├── Middlewares/          # FreeRTOS / CMSIS-DSP / USB
├── cmake/                # CubeMX 工具链与 stm32cubemx 规则（保持原样不侵入）
└── *.ioc / *.ld / *.s
```

## `board.cmake` 最小模板

```cmake
set(JF_BOARD_TOOLCHAIN "toolchain.cmake")
```

## BSP 实现清单（对应 `Common/Bsp/` 契约）

| 契约头文件 | 核心能力 | 运行期覆写与隔离要求 |
|---|---|---|
| `bsp_status.h` | 统一错误码 `bsp_status_t` | 纯 C 公共头 |
| `bsp_dcache.h` | DMA 缓存行 Clean / Invalidate | 无 D-Cache 平台为空实现 |
| `bsp_dwt.h` | 64 位无回绕微秒计时、超时器、耗时统计 | 临界区防 32 位回绕竞态 |
| `bsp_can.h` | 逻辑总线、不透明句柄、掩码路由、Bus-Off 自恢复、诊断计数 | 支持 Classic 1M / FD 5M 切换 |
| `bsp_uart.h` | 逻辑端口、32B 对齐 DMA 空闲接收、带 `ctx` 回调、错误自恢复 | 支持波特率、物理数据位、校验、停止位覆写 |
| `bsp_pwm.h` | 逻辑定时器通道、动态改周期/频率与占空比 | 按芯片时钟树重算最优预分频 |
| `bsp_gpio.h` | 通用 `BSP_PIN(port, num)` 读写翻转与 EXTI 回调 | 芯片端口自动解码，新增引脚零维护 |
| `bsp_spi.h` | 逻辑总线、片选管理、阻塞/IT/DMA 收发与全双工 | 自动处理 DMA D-Cache |
| `bsp_i2c.h` | 逻辑总线、7 位地址自动换算、收发与 8/16 位寄存器访问 | 自动处理 DMA D-Cache |
| `bsp_adc.h` | 轮询式单通道采样与自校准 | 支持切通道丢弃首采与均值滤波 |
| `bsp_tim.h` | 定时器周期中断与带 `ctx` 回调 | 支持运行期重设频率 |
| `bsp_usb.h` | USB CDC 回调、就绪/忙查询与异步发包 | 屏蔽全速/高速设备栈差异 |

## 接入原则

- 不修改 `.ld` 链接脚本，不在 `cmake/gcc-arm-none-eabi.cmake` 中夹带框架自定义变量。
- BSP 实现层严禁向上暴露 HAL 句柄、芯片寄存器类型或具体业务模块依赖。
- 新增板卡后，先让节点在 `node.cmake` 中绑定该板卡名，再运行 `python scripts/generate_cmake_presets.py` 刷新预设。
