/**
 * @file td_fhan.c
 * @brief 韩京清非线性最速跟踪微分器（fhan）实现。
 */

#include "td_fhan.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>

bool td_fhan_init(td_fhan_t *td, float r, float h0, float init_val)
{
    if (td == NULL || !isfinite(r) || r <= 0.0f || !isfinite(h0) || h0 <= 0.0f)
        return false;

    td->r = r;
    td->h0 = h0;
    td->x1 = isfinite(init_val) ? init_val : 0.0f;
    td->x2 = 0.0f;
    td->initialized = true;
    return true;
}

void td_fhan_reset(td_fhan_t *td, float init_val)
{
    if (td == NULL)
        return;
    td->x1 = isfinite(init_val) ? init_val : 0.0f;
    td->x2 = 0.0f;
}

float td_fhan_update(td_fhan_t *td, float target, float dt_s)
{
    if (td == NULL || !td->initialized || !isfinite(target) || !isfinite(dt_s) || dt_s <= 0.0f)
        return (td != NULL) ? td->x1 : 0.0f;

    const float h = td->h0;
    const float r = td->r;
    const float d = r * h * h;
    const float a0 = h * td->x2;
    const float y = (td->x1 - target) + a0;
    const float a1 = sqrtf(d * (d + 8.0f * fabsf(y)));
    const float a2 = a0 + math_sign(y) * (a1 - d) * 0.5f;
    const float sy = 0.5f * (math_sign(y + d) - math_sign(y - d));
    const float a = (a0 + y - a2) * sy + a2;
    const float sa = 0.5f * (math_sign(a + d) - math_sign(a - d));
    const float fh = -r * (a / d - math_sign(a)) * sa - r * math_sign(a);

    td->x1 += dt_s * td->x2;
    td->x2 += dt_s * fh;
    return td->x1;
}
