# 标准板卡目录（Boards）

`Boards/<board>/` 按标准化主控板 PCB 划分（例如 `DM_MC02_H723`、`DJI_C_F407`），每个目录自包含一份完整 CubeMX 工程与板级 BSP。

## 目录布局

```text
Boards/<board>/
├── board.cmake           # 声明 JF_BOARD_TOOLCHAIN（相对本目录的工具链路径）
├── toolchain.cmake       # 薄包装工具链，修正相对链接脚本路径，避免修改 CubeMX 生成文件
├── CMakeLists.txt        # 导入 stm32cubemx，挂接板级 BSP 并导出 jf_board_iface
├── BSP/                  # 板级外设薄封装（含运行期参数覆写接口）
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

## BSP 中性接口契约

| 模块 | 必须提供的核心能力 | 运行期覆写要求 |
|---|---|---|
| `jf_bsp_can.h` | 中性句柄别名、过滤配置、发帧、静态表路由分发、收发统计 | 支持切经典 CAN / FD 模式与 FIFO |
| `jf_bsp_uart.h` | DMA 空闲接收、双缓冲、发送接口、静态表路由分发 | 支持按节点配置重设波特率、校验与停止位 |
| `jf_bsp_spi.h` | 阻塞/DMA 读写、片选封装、中断回调注册 | 按需支持分频配置 |
| `jf_bsp_pwm.h` | 通道启停、占空比与频率设置 | 支持运行期改频与占空比 |
| `jf_bsp_dwt.h` | 周期计数初始化、高精度时间间隔读取、微秒级耗时统计 | — |
| `jf_bsp_usb.h` | 屏蔽全速/高速 CDC 发送函数名差异 | — |
| `jf_bsp_dcache.h` | DMA 收发区 Cache 清理/失效封装（无 D-Cache 平台为空操作） | — |

## 接入原则

- 不修改 `.ld` 链接脚本，不在 `cmake/gcc-arm-none-eabi.cmake` 中夹带框架自定义变量。
- 新增板卡后，先让节点在 `node.cmake` 中绑定该板卡名，再运行 `python scripts/generate_cmake_presets.py` 刷新预设。
