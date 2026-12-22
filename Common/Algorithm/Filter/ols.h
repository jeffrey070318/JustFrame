/**
 * @file ols.h
 * @brief 滑动窗口普通最小二乘（OLS）在线线性拟合平滑与一阶微分器。
 */

#ifndef JF_OLS_H
#define JF_OLS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OLS_MAX_ORDER 32u

typedef struct
{
    float x[OLS_MAX_ORDER];
    float y[OLS_MAX_ORDER];
    uint8_t order;
    uint8_t count;
    float t;
    float k; /* 最新拟合斜率 dy/dt */
    float b; /* 最新拟合截距 */
    float smooth;
    bool initialized;
} ols_t;

bool ols_init(ols_t *ols, uint8_t order);
void ols_reset(ols_t *ols);

/* 喂入新采样值与时间步长 dt_s [s]，更新拟合斜率 k 与平滑值 smooth。 */
bool ols_update(ols_t *ols, float dt_s, float sample);

float ols_derivative(const ols_t *ols);
float ols_smooth(const ols_t *ols);


#ifdef __cplusplus
}
#endif

#endif
