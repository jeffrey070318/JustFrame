/**
 * @file test_framework_smoke.c
 * @brief 验证主机测试环境下 Common 头文件与芯片中立头可无 MCU 依赖编译运行。
 */

#include <stdio.h>
#include "jf_hal.h"

int main(void)
{
#ifndef JF_HOST_TEST
    fprintf(stderr, "缺少 JF_HOST_TEST 宏定义\n");
    return 1;
#else
    return 0;
#endif
}
