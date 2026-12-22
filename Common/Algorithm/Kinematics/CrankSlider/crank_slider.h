/**
 * @file crank_slider.h
 * @brief 曲柄-连杆-竖直滑块机构正逆运动学与局部雅可比微动逆解（带奇异区保护）。
 */

#ifndef CRANK_SLIDER_H
#define CRANK_SLIDER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float crank_len_m;       /* 曲柄长 L1 [m]，须 > 0 */
    float rod_len_m;         /* 连杆长 L2 [m]，须 > crank_len_m */
    float offset_m;          /* 滑块导轨偏心距 e [m]（同轴填 0） */
    float min_abs_dy_dtheta; /* 局部逆解防奇异最小 |dy/dtheta| [m/rad]（0 默认 1e-4） */
} crank_slider_cfg_t;

typedef struct
{
    crank_slider_cfg_t cfg;
    bool valid;
} crank_slider_t;

bool crank_slider_init(crank_slider_t *cs, const crank_slider_cfg_t *cfg);

/* 正解：由曲柄角 theta_rad 求解滑块位置 y_out [m] 与局部雅可比 dy/dtheta [m/rad]。 */
bool crank_slider_forward(const crank_slider_t *cs, float theta_rad,
                          float *y_m_out, float *dy_dtheta_out);

/* 微动逆解：给定当前曲柄角与滑块目标增量 delta_y_m，通过局部雅可比反算曲柄角增量 delta_theta_rad。 */
bool crank_slider_delta_inverse(const crank_slider_t *cs, float cur_theta_rad,
                                float delta_y_m, float *delta_theta_rad_out);


#ifdef __cplusplus
}
#endif

#endif
