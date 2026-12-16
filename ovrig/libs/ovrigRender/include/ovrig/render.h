/* ovrig/render.h -- the viewport renderer, independent of its backend.
 *
 * Backends: ovrtx (Windows, Linux; NVIDIA RTX), metal (macOS; ovRig's own)
 * and null (tests and headless runs). The renderer loads the stage's
 * renderable content itself from the root layer, then takes evaluated poses
 * as pose packets (ovrig/abi.h) and in-viewport UI as overlay draw lists.
 * It never sees RigExec or an OpenUSD type.
 */
#ifndef OVRIG_RENDER_H
#define OVRIG_RENDER_H

#include "ovrig/abi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ovrig_renderer ovrig_renderer_t;

typedef enum ovrig_render_backend {
    OVRIG_RENDER_AUTO = 0, /* ovrtx on Windows and Linux, metal on macOS */
    OVRIG_RENDER_NULL = 1,
    OVRIG_RENDER_OVRTX = 2,
    OVRIG_RENDER_METAL = 3
} ovrig_render_backend_t;

typedef enum ovrig_render_mode {
    OVRIG_RENDER_MODE_INTERACTIVE =
        0, /* real-time; ovrtx RTX real-time, metal raster */
    OVRIG_RENDER_MODE_PATH_TRACED = 1 /* progressive */
} ovrig_render_mode_t;

typedef struct ovrig_render_desc {
    uint32_t abi_version; /* OVRIG_ABI_VERSION */
    ovrig_render_backend_t backend;
    ovrig_str_t root_layer; /* the same layer the scene opened */
    void *
        native_window; /* HWND, xcb/wayland surface, CAMetalLayer; NULL: offscreen */
    uint32_t width;
    uint32_t height;
    int32_t
        cuda_device; /* -1: backend default; picking needs device 0 on ovrtx */
} ovrig_render_desc_t;

/* True when the backend can run on this machine (SDK present, GPU suitable). */
OVRIG_API bool ovrig_render_backend_available(ovrig_render_backend_t backend);
OVRIG_API ovrig_status_t ovrig_render_create(const ovrig_render_desc_t *desc,
                                             ovrig_renderer_t **out_renderer);
OVRIG_API void ovrig_render_destroy(ovrig_renderer_t *renderer);
OVRIG_API ovrig_render_backend_t
ovrig_render_backend(const ovrig_renderer_t *renderer);
OVRIG_API ovrig_str_t ovrig_render_last_error(void);

OVRIG_API ovrig_status_t ovrig_render_resize(ovrig_renderer_t *renderer,
                                             uint32_t width, uint32_t height);
OVRIG_API ovrig_status_t ovrig_render_set_mode(ovrig_renderer_t *renderer,
                                               ovrig_render_mode_t mode);
OVRIG_API ovrig_status_t ovrig_render_set_camera(ovrig_renderer_t *renderer,
                                                 const ovrig_camera_t *camera);

/* Pose packets name prims by the scene's path ids (ovrig_scene_path_id).
 * The renderer does not link the scene library, so the application binds
 * each id it will publish to its path text first. Rebinding an id replaces
 * its text. */
OVRIG_API ovrig_status_t ovrig_render_bind_paths(ovrig_renderer_t *renderer,
                                                 const ovrig_path_id_t *ids,
                                                 const ovrig_str_t *prim_paths,
                                                 uint32_t count);

/* Writes a generation's poses into the backend's scene store. Every prim id
 * in the packet must be bound, or the packet is refused with
 * OVRIG_NOT_FOUND. Generations
 * must increase; an older packet is refused with OVRIG_INVALID_ARGUMENT. */
OVRIG_API ovrig_status_t ovrig_render_publish_pose(
    ovrig_renderer_t *renderer, const ovrig_pose_packet_t *packet);

/* Replaces the onion skin's ghosts: `usda` is a layer whose default prim is
 * added to the rendered stage at /OvRig/Ghosts (ovrig_scene_ghost_layer writes
 * one). Empty text removes them. A backend that cannot draw them accepts the
 * call and draws nothing. */
OVRIG_API ovrig_status_t ovrig_render_set_ghosts(ovrig_renderer_t *renderer,
                                                 ovrig_str_t usda);
/* Moves the points of bound prims outside a pose: the ghosts'. */
OVRIG_API ovrig_status_t
ovrig_render_write_points(ovrig_renderer_t *renderer,
                          const ovrig_points_span_t *points, uint32_t count);
/* Replaces the weight heat mesh: `usda` is a layer whose default prim is
 * added to the rendered stage at /OvRig/Heat (ovrig_scene_heat_layer writes
 * one). Empty text removes it. A backend that cannot draw it accepts the
 * call and draws nothing. */
OVRIG_API ovrig_status_t ovrig_render_set_heat(ovrig_renderer_t *renderer,
                                               ovrig_str_t usda);
/* Sets primvars:displayColor of bound prims, a colour a point: each span's
 * `points` are r, g, b in 0 to 1. The heat mesh's. */
OVRIG_API ovrig_status_t
ovrig_render_write_colors(ovrig_renderer_t *renderer,
                          const ovrig_points_span_t *colors, uint32_t count);
/* Places bound prims outside a pose: `matrices` holds a row-vector world
 * matrix, 16 doubles, for each of `prims`. */
OVRIG_API ovrig_status_t ovrig_render_write_xforms(ovrig_renderer_t *renderer,
                                                   const ovrig_path_id_t *prims,
                                                   const double *matrices,
                                                   uint32_t count);

/* Tells the renderer which authored prims changed (from the scene's change
 * notices) so it reloads them from the stage. */
OVRIG_API ovrig_status_t ovrig_render_notify_edits(
    ovrig_renderer_t *renderer, const ovrig_str_t *prim_paths, uint32_t count,
    bool structural);

/* Replaces what the renderer draws of the stage with `usda`, the
 * application's stage flattened into one layer (ovrig_scene_flattened_text).
 * For a backend with a USD of its own (ovrtx's ovstage), which reads the
 * stage's files from disk and cannot see edits held in the application's
 * memory: a prim deleted in a layer's text, say. Its view, lights and the
 * layers set beside the stage (ghosts, heat) are kept. A backend that reads
 * the application's own stage returns OVRIG_UNAVAILABLE and needs no copy;
 * check with ovrig_render_reads_own_stage before flattening one. */
OVRIG_API ovrig_status_t ovrig_render_reload_stage(ovrig_renderer_t *renderer,
                                                   ovrig_str_t usda);
/* Whether the renderer reads the stage with a USD of its own, so edits held
 * in the application's memory reach it only through
 * ovrig_render_reload_stage. */
OVRIG_API bool ovrig_render_reads_own_stage(const ovrig_renderer_t *renderer);

/* The in-viewport UI, composited over the scene in the next frame. The list
 * is copied; the caller keeps ownership. */
OVRIG_API ovrig_status_t ovrig_render_set_overlay(
    ovrig_renderer_t *renderer, const ovrig_overlay_draw_list_t *overlay);

/* Renders and presents one frame at the newest published generation. */
OVRIG_API ovrig_status_t ovrig_render_frame(ovrig_renderer_t *renderer);
OVRIG_API ovrig_status_t ovrig_render_published_generation(
    const ovrig_renderer_t *renderer, ovrig_generation_t *out_generation);

/* ---- Picking and selection --------------------------------------------- */

typedef struct ovrig_pick_hit {
    ovrig_str_t prim_path; /* valid until the next fetch */
    double world_position[3];
    float world_normal[3];
    uint32_t instance_id;
} ovrig_pick_hit_t;

/* Copies the last frame's colour into `out_pixels` as 8-bit RGBA rows, top
 * row first, for a host that presents the pixels itself. Always reports the
 * frame's size; OVRIG_INVALID_ARGUMENT when `capacity_bytes` is below
 * width * height * 4 (pass NULL and 0 to ask for the size). OVRIG_PENDING
 * before the first frame; OVRIG_UNAVAILABLE when the backend presents to its
 * own surface, or a presenter takes the colour without keep_cpu_color. */
OVRIG_API ovrig_status_t ovrig_render_read_color(ovrig_renderer_t *renderer,
                                                 uint8_t *out_pixels,
                                                 size_t capacity_bytes,
                                                 uint32_t *out_width,
                                                 uint32_t *out_height);

/* Queues a pick for the next frame over an NDC rectangle (-1..1, y up). */
OVRIG_API ovrig_status_t ovrig_render_enqueue_pick(ovrig_renderer_t *renderer,
                                                   float left, float top,
                                                   float right, float bottom,
                                                   uint32_t *out_ticket);
/* OVRIG_PENDING until the frame that served the ticket has finished. */
OVRIG_API ovrig_status_t ovrig_render_fetch_pick(ovrig_renderer_t *renderer,
                                                 uint32_t ticket,
                                                 ovrig_pick_hit_t *out_hits,
                                                 uint32_t capacity,
                                                 uint32_t *out_count);

/* Selection groups draw outlines (and optional fills). Group 0 clears. */
OVRIG_API ovrig_status_t
ovrig_render_set_selection(ovrig_renderer_t *renderer, uint32_t group,
                           const ovrig_str_t *prim_paths, uint32_t count);
OVRIG_API ovrig_status_t ovrig_render_set_selection_style(
    ovrig_renderer_t *renderer, uint32_t group, ovrig_rgba_t outline,
    ovrig_rgba_t fill, float width_pixels);

/* ---- Mapped buffers for GPU writers (ovrigDeform) ---------------------- */

typedef struct ovrig_mapped_points {
    uint64_t handle;
    ovrig_buffer_view_t points; /* float xyz triples */
    uint32_t point_count;
} ovrig_mapped_points_t;

/* Maps a prim's display points for writing in the requested memory, seeded
 * with its current points. The writes become visible at `generation`; a
 * backend may land them with the next frame instead (ovrtx does). */
OVRIG_API ovrig_status_t ovrig_render_map_points(
    ovrig_renderer_t *renderer, ovrig_str_t prim_path, ovrig_memory_t memory,
    ovrig_generation_t generation, ovrig_mapped_points_t *out_mapped);
/* `stream` is a CUDA stream (cudaStream_t) for CUDA mappings, else NULL. */
OVRIG_API ovrig_status_t ovrig_render_unmap_points(ovrig_renderer_t *renderer,
                                                   uint64_t handle,
                                                   void *stream);

/* ---- Presenting to a window --------------------------------------------- */

/* A presenter shows a renderer's frames in a native window without a trip
 * through CPU memory: the backend's colour stays on the GPU (ovrtx: a CUDA
 * array) and is copied into an image shared with the window's graphics API,
 * which composites the overlay layer over it and presents. Only one
 * presenter per renderer; destroy it before the renderer. The null backend
 * has none; the metal backend renders on the presenter's queue, so its
 * colour is a texture the window samples directly. */
typedef struct ovrig_presenter ovrig_presenter_t;

typedef enum ovrig_present_api {
    OVRIG_PRESENT_AUTO = 0, /* D3D12 on Windows, Metal on macOS, else Vulkan */
    OVRIG_PRESENT_D3D12 = 1,
    OVRIG_PRESENT_VULKAN = 2,
    OVRIG_PRESENT_METAL = 3 /* the metal backend only */
} ovrig_present_api_t;

typedef enum ovrig_window_kind {
    OVRIG_WINDOW_WIN32 = 1, /* display: HINSTANCE or NULL; window: HWND */
    OVRIG_WINDOW_XLIB = 2,  /* display: Display *; window: Window */
    OVRIG_WINDOW_XCB =
        3, /* display: xcb_connection_t *; window: xcb_window_t */
    OVRIG_WINDOW_WAYLAND = 4, /* display: wl_display *; window: wl_surface * */
    OVRIG_WINDOW_APPKIT = 5   /* display: NULL; window: NSView * */
} ovrig_window_kind_t;

typedef struct ovrig_native_window {
    ovrig_window_kind_t kind;
    void *display;
    uint64_t window;
} ovrig_native_window_t;

typedef struct ovrig_present_desc {
    uint32_t abi_version; /* OVRIG_ABI_VERSION */
    ovrig_present_api_t api;
    ovrig_native_window_t window;
    uint32_t width; /* the window's client size in pixels */
    uint32_t height;
    bool vsync;
    /* Also copy every frame to the CPU so ovrig_render_read_color keeps
     * answering. Without it read_color reports OVRIG_UNAVAILABLE. */
    bool keep_cpu_color;
} ovrig_present_desc_t;

typedef struct ovrig_present_params {
    /* Where the frame's top-left pixel lands in the window. */
    int32_t scene_x;
    int32_t scene_y;
    /* 0..1: how much the scene is darkened under the layer. */
    float dim;
    /* Keep a CPU copy of what this present shows, for
     * ovrig_presenter_read_back. */
    bool read_back;
} ovrig_present_params_t;

OVRIG_API ovrig_status_t ovrig_presenter_create(
    ovrig_renderer_t *renderer, const ovrig_present_desc_t *desc,
    ovrig_presenter_t **out_presenter);
OVRIG_API void ovrig_presenter_destroy(ovrig_presenter_t *presenter);
OVRIG_API ovrig_present_api_t
ovrig_presenter_api(const ovrig_presenter_t *presenter);
OVRIG_API ovrig_status_t ovrig_presenter_resize(ovrig_presenter_t *presenter,
                                                uint32_t width,
                                                uint32_t height);
/* The layer drawn over the scene: premultiplied 8-bit RGBA rows, top row
 * first, the window's size. Copied; uploaded by the next present. The
 * window shows out = layer.rgb + (1 - layer.a) * base, where base is the
 * scene darkened by `dim` inside the scene's rectangle and black outside. */
OVRIG_API ovrig_status_t ovrig_presenter_set_layer(ovrig_presenter_t *presenter,
                                                   const uint8_t *rgba,
                                                   uint32_t width,
                                                   uint32_t height);
/* Glass under the layer: where the map's alpha is above zero, base is the
 * scene seen through a lens, by that much. `rgba` holds 8-bit rows, top row
 * first, `width` by `height`, its top-left at `x`, `y` in the window. Each
 * pixel says where the scene is read, shifted by (r - 128) / 4 and
 * (g - 128) / 4 pixels; how frosted it is there, b / 255 (a soft blur about
 * 6 pixels wide, mixed with the sharp scene, whose red is read 8% further
 * along the shift and blue 8% less); and how much of it is glass, a / 255.
 * The lensed scene is darkened by `dim` like the rest. Copied; uploaded by
 * the next present. A width or height of zero removes the glass. */
OVRIG_API ovrig_status_t ovrig_presenter_set_glass(ovrig_presenter_t *presenter,
                                                   const uint8_t *rgba,
                                                   int32_t x, int32_t y,
                                                   uint32_t width,
                                                   uint32_t height);
/* Shows the newest frame (or the last one again when ovrig_render_frame
 * has not run since) under the layer. */
OVRIG_API ovrig_status_t ovrig_presenter_present(
    ovrig_presenter_t *presenter, const ovrig_present_params_t *params);
/* What the last present with read_back showed, as 8-bit RGBA rows, top row
 * first; sizes and capacity as ovrig_render_read_color. OVRIG_PENDING
 * before such a present. */
OVRIG_API ovrig_status_t ovrig_presenter_read_back(ovrig_presenter_t *presenter,
                                                   uint8_t *out_pixels,
                                                   size_t capacity_bytes,
                                                   uint32_t *out_width,
                                                   uint32_t *out_height);

#ifdef __cplusplus
}
#endif

#endif /* OVRIG_RENDER_H */
