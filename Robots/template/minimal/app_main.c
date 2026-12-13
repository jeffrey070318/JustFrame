/**
 * @file app_main.c
 * @brief 最小兵种节点入口模板，仅通过平台无关 BSP 接口与板级引脚表完成初始化。
 */

#include "board_pins.h"
#include "bsp_dwt.h"

void jf_app_init(void)
{
    bsp_dwt_init(BOARD_CPU_FREQ_MHZ);
}
