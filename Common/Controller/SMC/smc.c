/**
 * @file smc.c
 * @brief 二阶系统滑模控制器实现。
 */

#include "smc.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool smc_cfg_valid(const smc_cfg_t *c)
{
    return c != NULL &&
           isfinite(c->c) && c->c > 0.0f &&
           isfinite(c->k) && c->k >= 0.0f &&
           isfinite(c->epsilon) && c->epsilon >= 0.0f &&
           isfinite(c->phi) && c->phi > 0.0f &&
           isfinite(c->error_eps) && c->error_eps >= 0.0f &&
           isfinite(c->u_max) && c->u_max >= 0.0f &&
           isfinite(c->gx) && fabsf(c->gx) >= 1e-6f;
}

static float smc_fail(smc_t *smc)
{
    if (smc != NULL)
    {
        const smc_cfg_t saved = smc->cfg;
        memset(smc, 0, sizeof(*smc));
        smc->cfg = saved;
    }
    return 0.0f;
}

bool smc_init(smc_t *smc, const smc_cfg_t *cfg)
{
    if (smc == NULL || cfg == NULL)
        return false;

    smc_cfg_t norm = *cfg;
    if (norm.phi == 0.0f)
        norm.phi = 1.0f;
    if (!smc_cfg_valid(&norm))
        return false;

    memset(smc, 0, sizeof(*smc));
    smc->cfg = norm;
    return true;
}

void smc_reset(smc_t *smc, float ref, float dref)
{
    (void)smc_fail(smc);
    if (smc == NULL || !isfinite(ref) || !isfinite(dref))
        return;

    smc->ref_last = ref;
    smc->dref = dref;
    smc->ref_ready = true;
}

float smc_update(smc_t *smc, float x, float dx, float ref, float dt_s)
{
    if (smc == NULL)
        return 0.0f;
    if (!smc_cfg_valid(&smc->cfg) || !isfinite(x) || !isfinite(dx) ||
        !isfinite(ref) || !isfinite(dt_s) || dt_s <= 0.0f)
        return smc_fail(smc);

    if (!smc->ref_ready)
        smc_reset(smc, ref, 0.0f);

    const float error = x - ref;
    const float dref = (ref - smc->ref_last) / dt_s;
    const float ddref = (dref - smc->dref) / dt_s;
    const float s = smc->cfg.c * error + dx - dref;
    const float sat = math_abs_clamp(s / smc->cfg.phi, 1.0f);
    float u = -(smc->cfg.k * sat + smc->cfg.epsilon * s +
                smc->cfg.c * (dx - dref) - ddref) / smc->cfg.gx;

    if (!isfinite(error) || !isfinite(dref) || !isfinite(ddref) || !isfinite(s) || !isfinite(u))
        return smc_fail(smc);

    if (fabsf(error) < smc->cfg.error_eps)
        u = 0.0f;

    smc->error_last = smc->error;
    smc->error = error;
    smc->dref = dref;
    smc->ddref = ddref;
    smc->ref_last = ref;
    smc->s = s;
    smc->u = math_abs_clamp(u, smc->cfg.u_max);
    smc->valid = true;
    return smc->u;
}
