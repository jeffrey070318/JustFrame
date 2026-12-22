/**
 * @file ps2.h
 * @brief PS2 游戏手柄 9 字节交互协议解析（16 键位掩码 + 4 模拟摇杆轴归一化）。
 */

#ifndef JF_PS2_H
#define JF_PS2_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t mode;       /* 0x41=数字红灯关, 0x73=模拟红灯亮 */
    uint16_t key_mask;  /* 1 表示按下（已取反原始低有效位） */
    float rx;           /* 右摇杆 X [-1, 1] */
    float ry;           /* 右摇杆 Y [-1, 1]（向上为正） */
    float lx;           /* 左摇杆 X [-1, 1] */
    float ly;           /* 左摇杆 Y [-1, 1]（向上为正） */
    bool valid;
} ps2_state_t;

/* 解析 PS2 经典 9 字节返回帧（raw[1]=mode, raw[2]=0x5A, raw[3..4]=按键低有效, raw[5..8]=RX/RY/LX/LY）。 */
bool ps2_parse_frame(const uint8_t raw[9], ps2_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
