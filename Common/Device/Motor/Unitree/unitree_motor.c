/**
 * @file unitree_motor.c
 * @brief 宇树 GO-M8010-6 关节电机 RS485 协议实现。
 */

#include "unitree_motor.h"
#include "crc.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool unitree_go_pack_cmd(const unitree_go_cmd_t *cmd, uint8_t out_frame[UNITREE_GO_TX_LEN])
{
    if (cmd == NULL || out_frame == NULL || cmd->motor_id > 15u)
        return false;

    out_frame[0] = 0xFEu;
    out_frame[1] = 0xEEu;
    out_frame[2] = (uint8_t)((cmd->motor_id & 0x0Fu) | ((cmd->mode & 0x07u) << 4));

    const int16_t tau_q = (int16_t)lrintf(math_clamp(cmd->torque_nm * 256.0f, -32768.0f, 32767.0f));
    const int16_t vel_q = (int16_t)lrintf(math_clamp((cmd->vel_rad_s / MATH_TWO_PI) * 256.0f, -32768.0f, 32767.0f));
    const int32_t pos_q = (int32_t)lrintf((cmd->pos_rad / MATH_TWO_PI) * 32768.0f);
    const uint16_t kp_q = (uint16_t)lrintf(math_clamp(cmd->kp * 1280.0f, 0.0f, 32767.0f));
    const uint16_t kd_q = (uint16_t)lrintf(math_clamp(cmd->kd * 1280.0f, 0.0f, 32767.0f));

    put_le16(&out_frame[3], (uint16_t)tau_q);
    put_le16(&out_frame[5], (uint16_t)vel_q);
    put_le32(&out_frame[7], (uint32_t)pos_q);
    put_le16(&out_frame[11], kp_q);
    put_le16(&out_frame[13], kd_q);

    const uint16_t crc = crc16_ccitt_zero(out_frame, 15u);
    put_le16(&out_frame[15], crc);
    return true;
}

bool unitree_go_parse_resp(const uint8_t frame[UNITREE_GO_RX_LEN], unitree_go_state_t *out)
{
    if (frame == NULL || out == NULL)
        return false;
    if (frame[0] != 0xFDu || frame[1] != 0xEEu)
        return false;

    const uint16_t rx_crc = get_le16(&frame[14]);
    if (crc16_ccitt_zero(frame, 14u) != rx_crc)
        return false;

    memset(out, 0, sizeof(*out));
    out->motor_id = (uint8_t)(frame[2] & 0x0Fu);
    out->mode = (uint8_t)((frame[2] >> 4) & 0x07u);
    out->torque_nm = (float)(int16_t)get_le16(&frame[3]) / 256.0f;
    out->vel_rad_s = ((float)(int16_t)get_le16(&frame[5]) / 256.0f) * MATH_TWO_PI;
    out->pos_rad = ((float)(int32_t)get_le32(&frame[7]) / 32768.0f) * MATH_TWO_PI;
    out->temp_c = (int8_t)frame[11];
    out->error_code = (uint8_t)(frame[12] & 0x07u);
    out->foot_force = (uint16_t)(((uint16_t)(frame[12] >> 3)) | ((uint16_t)(frame[13] & 0x7Fu) << 5));
    out->valid = true;
    return true;
}

bsp_status_t unitree_go_send(bsp_rs485_t *rs485, const unitree_go_cmd_t *cmd)
{
    uint8_t frame[UNITREE_GO_TX_LEN];
    if (!unitree_go_pack_cmd(cmd, frame))
        return BSP_ERR_INVALID_ARG;
    return bsp_rs485_send(rs485, frame, UNITREE_GO_TX_LEN);
}
