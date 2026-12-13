/**
 * @file app_main.c
 * @brief 最小兵种节点入口模板，仅通过平台无关 BSP 接口与板级引脚表完成初始化。
 */

#include "jf_board_pins.h"
#include "jf_bsp_dwt.h"

void JF_AppInit(void)
{
    jf_dwt_init(JF_BOARD_CPU_FREQ_MHZ);
}
