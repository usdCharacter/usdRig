/* ovrig/abi.h -- plain types shared across ovRig's C ABIs.
 *
 * Every ovRig C++ library publishes one C11 header that includes only the C
 * standard headers and this file. The types here are how the libraries meet:
 * the scene produces pose packets and path ids, the renderer consumes them,
 * the overlay system produces draw lists, and input arrives as pointer
 * samples. No library includes another library's header; the application
 * moves these values between them.
 *
 * Rules for this header (checked by ovrig/tools/check_layers.py):
 *   - C11, no C++ in the public surface; plain structs and enums only.
 *   - No OpenUSD, RigExec, ovrtx, CUDA, Metal or Vulkan type.
 *   - Views borrow; ownership stays with the library that produced the value
 *     until the matching release call.
 *   - Matrices are row-vector, double[16], translation at [12..14], the
 *     OpenUSD convention.
 */
#ifndef OVRIG_ABI_H
#define OVRIG_ABI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bumped on any change to a struct layout or enum value in an ovRig header.
 * Every create call takes the caller's version and refuses a mismatch. */
#define OVRIG_ABI_VERSION 1u

#if defined(_WIN32)
#if defined(OVRIG_BUILDING_LIBRARY)
#define OVRIG_API __declspec(dllexport)
#else
#define OVRIG_API __declspec(dllimport)
#endif
#else
#define OVRIG_API __attribute__((visibility("default")))
#endif

typedef enum ovrig_status {
    OVRIG_OK = 0,
    OVRIG_ERROR = 1, /* see the library's last_error call */
    OVRIG_INVALID_ARGUMENT = 2,
    OVRIG_UNAVAILABLE = 3,   /* backend or SDK not present on this machine */
    OVRIG_UNIMPLEMENTED = 4, /* declared API not implemented yet */
    OVRIG_ABI_MISMATCH = 5,
    OVRIG_NOT_FOUND = 6,
    OVRIG_PENDING = 7 /* async result not ready; ask again */
} ovrig_status_t;

/* A borrowed UTF-8 string; not NUL-terminated unless stated. */
typedef struct ovrig_str {
    const char *data;
    size_t size;
} ovrig_str_t;

/* Interned prim or property path. Ids come from the scene's path table and
 * are stable for the scene's lifetime; 0 is never a valid id. */
typedef uint64_t ovrig_path_id_t;
#define OVRIG_INVALID_PATH_ID ((ovrig_path_id_t)0)

/* A publication generation. The scene's RigExec publish generation becomes
 * the renderer's ordinal (ovstage ordinal on the ovrtx backend). Strictly
 * increasing per scene. */
typedef uint64_t ovrig_generation_t;

typedef enum ovrig_memory {
    OVRIG_MEMORY_CPU = 0,
    OVRIG_MEMORY_CUDA = 1, /* device pointer; sync with a CUDA stream */
    OVRIG_MEMORY_METAL = 2 /* MTLBuffer contents in shared storage */
} ovrig_memory_t;

typedef struct ovrig_buffer_view {
    void *data;
    size_t size_bytes;
    ovrig_memory_t memory;
    int32_t device; /* CUDA ordinal, or -1 */
} ovrig_buffer_view_t;

/* One mesh's or curve's moved points for a generation. */
typedef struct ovrig_points_span {
    ovrig_path_id_t prim;
    const float *points; /* xyz triples */
    uint32_t point_count;
} ovrig_points_span_t;

/* One primvar's display-only values (weights, heat, colours), or a matrix a
 * rig computes for a mesh's shader: four values of four components, its rows
 * in world space. */
typedef struct ovrig_primvar_span {
    ovrig_path_id_t prim;
    ovrig_str_t name;
    const float *values;
    uint32_t value_count;
    uint32_t components; /* 1, 3 or 4 */
} ovrig_primvar_span_t;

/* Everything one generation changed, as plain arrays. Produced by the scene,
 * consumed by the renderer. */
typedef struct ovrig_pose_packet {
    ovrig_generation_t generation;
    double time; /* USD time code */
    uint32_t xform_count;
    const ovrig_path_id_t *xform_prims;
    const double *xform_matrices; /* xform_count * 16, world, row-vector */
    uint32_t points_count;
    const ovrig_points_span_t *points;
    uint32_t primvar_count;
    const ovrig_primvar_span_t *primvars;
} ovrig_pose_packet_t;

typedef enum ovrig_projection {
    OVRIG_PROJECTION_PERSPECTIVE = 0,
    OVRIG_PROJECTION_ORTHOGRAPHIC = 1
} ovrig_projection_t;

typedef struct ovrig_camera {
    double world_from_camera[16]; /* row-vector */
    ovrig_projection_t projection;
    double vertical_fov_degrees; /* perspective */
    double ortho_height;         /* orthographic */
    double near_clip;
    double far_clip;
} ovrig_camera_t;

/* ---- In-viewport UI ---------------------------------------------------- */

typedef struct ovrig_rgba {
    float r, g, b, a;
} ovrig_rgba_t;

typedef enum ovrig_overlay_prim_kind {
    OVRIG_OVERLAY_RECT = 0,
    OVRIG_OVERLAY_ROUNDED_RECT = 1,
    OVRIG_OVERLAY_DISC = 2,
    OVRIG_OVERLAY_ARC = 3,      /* marking-menu wedges */
    OVRIG_OVERLAY_POLYLINE = 4, /* links, curves, outlines */
    OVRIG_OVERLAY_TEXT = 5,
    OVRIG_OVERLAY_ICON = 6,
    OVRIG_OVERLAY_POLYGON = 7, /* filled outline (even-odd), stroked edges */
    /* Panes of glass: rounded rectangle, ring segment. The renderer does not
     * draw these; the host rasterizes them and hands a presenter their map
     * (ovrig_presenter_set_glass). */
    OVRIG_OVERLAY_GLASS_RECT = 8,
    OVRIG_OVERLAY_GLASS_ARC = 9
} ovrig_overlay_prim_kind_t;

/* One overlay primitive in viewport pixels, origin top-left. Polylines and
 * text reference the draw list's shared arrays by offset and count. */
typedef struct ovrig_overlay_prim {
    ovrig_overlay_prim_kind_t kind;
    float x, y, w, h;      /* bounds; for ARC: centre x,y, inner w, outer h */
    float radius_or_width; /* corner radius, line width, or arc sweep start */
    float extra;           /* arc sweep end, or text size */
    ovrig_rgba_t fill;
    ovrig_rgba_t stroke;
    uint32_t first; /* into points or text bytes */
    uint32_t count;
    uint32_t layer; /* draw order; higher draws later */
} ovrig_overlay_prim_t;

typedef struct ovrig_overlay_draw_list {
    uint32_t prim_count;
    const ovrig_overlay_prim_t *prims;
    uint32_t point_count;
    const float *points; /* xy pairs */
    size_t text_size;
    const char *text; /* UTF-8, prims slice it */
    float dim_scene;  /* 0..1, dims the scene under full-viewport overlays */
} ovrig_overlay_draw_list_t;

/* ---- Input ------------------------------------------------------------- */

typedef enum ovrig_pointer_device {
    OVRIG_POINTER_MOUSE = 0,
    OVRIG_POINTER_PEN = 1,
    OVRIG_POINTER_ERASER = 2,
    OVRIG_POINTER_TOUCH = 3
} ovrig_pointer_device_t;

typedef enum ovrig_pointer_phase {
    OVRIG_POINTER_HOVER = 0,
    OVRIG_POINTER_DOWN = 1,
    OVRIG_POINTER_MOVE = 2,
    OVRIG_POINTER_UP = 3,
    OVRIG_POINTER_CANCEL = 4
} ovrig_pointer_phase_t;

/* A device-independent pointer sample, as the shell delivers it. */
typedef struct ovrig_pointer_sample {
    ovrig_pointer_device_t device;
    ovrig_pointer_phase_t phase;
    uint64_t contact_id; /* touch id, or pen/mouse device id */
    double timestamp_seconds;
    float x, y;           /* viewport pixels */
    float pressure;       /* 0..1; mouse reports 1 while pressed */
    float tilt_x, tilt_y; /* degrees */
    float twist;          /* degrees */
    float contact_major, contact_minor; /* touch ellipse, pixels */
    uint32_t buttons;   /* bit 0 primary, 1 secondary, 2 barrel */
    uint32_t modifiers; /* bit 0 shift, 1 ctrl, 2 alt, 3 meta */
} ovrig_pointer_sample_t;

#ifdef __cplusplus
}
#endif

#endif /* OVRIG_ABI_H */
