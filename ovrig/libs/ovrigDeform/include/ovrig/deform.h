/* ovrig/deform.h -- display-only GPU previews.
 *
 * ovrigDeform runs Warp kernels, compiled ahead of time to CUBIN, over point
 * and primvar buffers the renderer maps (ovrig_render_map_points). It never
 * evaluates a rig: RigExec is the only evaluator (AGENTS.md, unified
 * evaluation loop). These are viewport previews of work in progress, such as
 * a brush stroke before it is committed as an authored edit.
 *
 * No Python runs at run time. Without OVRIG_WITH_WARP every call returns
 * OVRIG_UNAVAILABLE.
 */
#ifndef OVRIG_DEFORM_H
#define OVRIG_DEFORM_H

#include "ovrig/abi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ovrig_deform ovrig_deform_t;

typedef enum ovrig_preview_kind {
    OVRIG_PREVIEW_WEIGHT_HEAT = 0,      /* weights -> colour ramp */
    OVRIG_PREVIEW_BRUSH_FALLOFF = 1,    /* brush centre, radius, pressure -> falloff */
    OVRIG_PREVIEW_SHAPE_DELTA = 2,      /* rest points + scaled deltas -> points */
    OVRIG_PREVIEW_ONION_TINT = 3        /* per-frame tint for onion skins */
} ovrig_preview_kind_t;

typedef struct ovrig_preview_params {
    ovrig_preview_kind_t kind;
    float brush_center[3];
    float brush_radius;
    float pressure;                     /* 0..1 from the pointer sample */
    float scale;                        /* shape weight, or heat range */
    ovrig_rgba_t tint;
} ovrig_preview_params_t;

typedef struct ovrig_deform_desc {
    uint32_t abi_version;               /* OVRIG_ABI_VERSION */
    int32_t cuda_device;                /* match the renderer's device */
    ovrig_str_t kernel_dir;             /* directory of AOT CUBIN modules */
} ovrig_deform_desc_t;

OVRIG_API bool ovrig_deform_available(void);
OVRIG_API ovrig_status_t ovrig_deform_create(const ovrig_deform_desc_t *desc,
                                             ovrig_deform_t **out_deform);
OVRIG_API void ovrig_deform_destroy(ovrig_deform_t *deform);
OVRIG_API ovrig_str_t ovrig_deform_last_error(void);

/* Enqueues one preview on `stream` (a CUDA stream, or NULL for the default).
 * `inputs` and `output` are device buffers; output is typically the points
 * or primvar buffer the renderer mapped. */
OVRIG_API ovrig_status_t ovrig_deform_run(ovrig_deform_t *deform,
                                          const ovrig_preview_params_t *params,
                                          const ovrig_buffer_view_t *inputs,
                                          uint32_t input_count,
                                          ovrig_buffer_view_t output,
                                          uint32_t element_count,
                                          void *stream);

#ifdef __cplusplus
}
#endif

#endif /* OVRIG_DEFORM_H */
