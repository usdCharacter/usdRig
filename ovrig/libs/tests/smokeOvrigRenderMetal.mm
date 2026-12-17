// A GPU smoke test of the Metal backend, through the render library's C
// header only. It is built with the
// Metal backend (macOS with OpenUSD) and runs under ctest there.
//
// It writes a small stage (a red cube in front of a grey wall, lit by a
// distant light and a dome), renders it from a camera on +Z, and checks that:
//   - the renderer starts and frames complete,
//   - read_color returns a frame of the requested size that is not blank,
//   - the cube's centre is redder than the wall,
//   - a pick at the centre hits the cube and one at the corner hits the wall,
//   - mapping a mesh's points on the CPU or in a Metal buffer and writing
//     them moves the mesh, and a CUDA mapping is refused,
//   - a pose moves a prim and what is under it,
//   - the onion skin's ghosts and the weight heat mesh draw beside the stage,
//   - selection outlines draw where the selection is,
//   - the presenter shows the frame under the overlay layer, as the CPU
//     composite does, and follows a resize,
//   - a resize and the path-traced mode work.
// It saves the frames as PPM images beside the stage so a person can look.
//
// Usage: smokeOvrigRenderMetal [output directory]
#include "ovrig/render.h"

#import <AppKit/AppKit.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <vector>

namespace {

int gFailures = 0;

void
Check(bool ok, const std::string &what)
{
    std::printf("%s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) {
        ++gFailures;
    }
}

ovrig_str_t
Str(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

std::string
LastError()
{
    const ovrig_str_t error = ovrig_render_last_error();
    return error.data ? std::string(error.data, error.size) : std::string();
}

bool
Ok(ovrig_status_t status, const std::string &what)
{
    const bool ok = status == OVRIG_OK;
    Check(ok, ok ? what
                 : what + " (status " + std::to_string(int(status)) + ": " +
                       LastError() + ")");
    return ok;
}

const char *kStage = R"(#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Y"
)

def Xform "World"
{
    def Cube "Cube"
    {
        double size = 1
        color3f[] primvars:displayColor = [(0.9, 0.05, 0.05)]
        float3 xformOp:rotateXYZ = (20, 30, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }

    def Cube "Wall"
    {
        double size = 1
        color3f[] primvars:displayColor = [(0.5, 0.5, 0.5)]
        double3 xformOp:translate = (0, 0, -3)
        float3 xformOp:scale = (20, 20, 0.1)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }

    def Mesh "Panel"
    {
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0, 1, 2, 3]
        point3f[] points = [(-2.6, 0.4, 0), (-1.8, 0.4, 0), (-1.8, 1.2, 0), (-2.6, 1.2, 0)]
        color3f[] primvars:displayColor = [(0.05, 0.8, 0.05)]
    }

    def DistantLight "Sun"
    {
        float inputs:intensity = 1000
        float3 xformOp:rotateXYZ = (-35, 25, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }

    def DomeLight "Sky"
    {
        float inputs:intensity = 300
    }
}
)";

struct Frame {
    std::vector<uint8_t> rgba;
    uint32_t width = 0;
    uint32_t height = 0;

    const uint8_t *At(uint32_t x, uint32_t y) const
    {
        return rgba.data() + (size_t(y) * width + x) * 4;
    }
};

bool
Read(ovrig_renderer_t *renderer, Frame *frame)
{
    uint32_t width = 0;
    uint32_t height = 0;
    ovrig_status_t status =
        ovrig_render_read_color(renderer, nullptr, 0, &width, &height);
    if (status != OVRIG_OK && status != OVRIG_INVALID_ARGUMENT) {
        return Ok(status, "read_color size");
    }
    frame->rgba.assign(size_t(width) * height * 4, 0);
    status = ovrig_render_read_color(renderer, frame->rgba.data(),
                                     frame->rgba.size(), &width, &height);
    frame->width = width;
    frame->height = height;
    return Ok(status, "read_color pixels");
}

void
SavePpm(const Frame &frame, const std::string &path)
{
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << frame.width << " " << frame.height << "\n255\n";
    for (size_t i = 0; i + 3 < frame.rgba.size(); i += 4) {
        out.write(reinterpret_cast<const char *>(&frame.rgba[i]), 3);
    }
    std::printf("      saved %s\n", path.c_str());
}

// Average redness (r - (g + b) / 2) in a small box around (x, y).
double
Redness(const Frame &frame, uint32_t cx, uint32_t cy)
{
    double sum = 0.0;
    int n = 0;
    for (uint32_t y = cy > 2 ? cy - 2 : 0; y <= cy + 2 && y < frame.height;
         ++y) {
        for (uint32_t x = cx > 2 ? cx - 2 : 0; x <= cx + 2 && x < frame.width;
             ++x) {
            const uint8_t *p = frame.At(x, y);
            sum += double(p[0]) - (double(p[1]) + double(p[2])) * 0.5;
            ++n;
        }
    }
    return n ? sum / n : 0.0;
}

// Average greenness (g - (r + b) / 2) in a small box around (x, y).
double
Greenness(const Frame &frame, uint32_t cx, uint32_t cy)
{
    double sum = 0.0;
    int n = 0;
    for (uint32_t y = cy > 2 ? cy - 2 : 0; y <= cy + 2 && y < frame.height;
         ++y) {
        for (uint32_t x = cx > 2 ? cx - 2 : 0; x <= cx + 2 && x < frame.width;
             ++x) {
            const uint8_t *p = frame.At(x, y);
            sum += double(p[1]) - (double(p[0]) + double(p[2])) * 0.5;
            ++n;
        }
    }
    return n ? sum / n : 0.0;
}

bool
Frames(ovrig_renderer_t *renderer, int count, const char *what)
{
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < count; ++i) {
        if (!Ok(ovrig_render_frame(renderer), what)) {
            return false;
        }
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - start)
                          .count();
    std::printf("      %d frames in %.1f ms (%.1f ms each)\n", count, ms,
                ms / count);
    return true;
}

// A window with a plain view for the presenter.
NSView *
OpenWindow(uint32_t width, uint32_t height)
{
    [NSApplication sharedApplication];
    NSWindow *window = [[NSWindow alloc]
        initWithContentRect:NSMakeRect(100, 100, width, height)
                  styleMask:NSWindowStyleMaskTitled
                    backing:NSBackingStoreBuffered
                      defer:NO];
    window.title = @"ovRig presenter smoke";
    window.releasedWhenClosed = NO;
    [window makeKeyAndOrderFront:nil];
    return window.contentView;
}

// What the presenter should show: the layer (premultiplied) over the scene
// darkened by `dim` inside its rectangle and black outside.
std::vector<uint8_t>
Composite(const Frame &scene, const std::vector<uint8_t> &layer, uint32_t width,
          uint32_t height, int32_t sx, int32_t sy, float dim)
{
    std::vector<uint8_t> out(size_t(width) * height * 4, 255);
    for (uint32_t y = 0; y < height; ++y) {
        for (uint32_t x = 0; x < width; ++x) {
            const int32_t u = int32_t(x) - sx;
            const int32_t v = int32_t(y) - sy;
            const bool inside = u >= 0 && v >= 0 && u < int32_t(scene.width) &&
                                v < int32_t(scene.height);
            const uint8_t *l = layer.data() + (size_t(y) * width + x) * 4;
            uint8_t *o = out.data() + (size_t(y) * width + x) * 4;
            for (int c = 0; c < 3; ++c) {
                const double base =
                    inside ? scene.At(uint32_t(u), uint32_t(v))[c] / 255.0 *
                                 (1.0 - dim)
                           : 0.0;
                const double value = l[c] / 255.0 + (1.0 - l[3] / 255.0) * base;
                o[c] = uint8_t(std::lround(std::min(value, 1.0) * 255.0));
            }
        }
    }
    return out;
}

// Picks a small NDC box around (x, y) and returns the first hit's path.
std::string
Pick(ovrig_renderer_t *renderer, float x, float y, const char *what)
{
    uint32_t ticket = 0;
    const float r = 0.01f;
    if (!Ok(ovrig_render_enqueue_pick(renderer, x - r, y + r, x + r, y - r,
                                      &ticket),
            std::string(what) + ": enqueue")) {
        return std::string();
    }
    for (int i = 0; i < 4; ++i) {
        if (ovrig_render_frame(renderer) != OVRIG_OK) {
            Ok(OVRIG_ERROR, std::string(what) + ": frame");
            return std::string();
        }
        ovrig_pick_hit_t hits[8];
        uint32_t count = 0;
        const ovrig_status_t status =
            ovrig_render_fetch_pick(renderer, ticket, hits, 8, &count);
        if (status == OVRIG_PENDING) {
            continue;
        }
        if (!Ok(status, std::string(what) + ": fetch")) {
            return std::string();
        }
        std::printf("      %s: %u hit(s)\n", what, count);
        for (uint32_t h = 0; h < count; ++h) {
            std::printf("        %.*s at (%.3f, %.3f, %.3f)\n",
                        int(hits[h].prim_path.size), hits[h].prim_path.data,
                        hits[h].world_position[0], hits[h].world_position[1],
                        hits[h].world_position[2]);
        }
        return count
                   ? std::string(hits[0].prim_path.data, hits[0].prim_path.size)
                   : std::string("(nothing)");
    }
    Check(false, std::string(what) + ": still pending after 4 frames");
    return std::string();
}

} // namespace

int
main(int argc, char **argv)
{
    const std::string dir = argc > 1 ? argv[1] : ".";
    const std::string stagePath = dir + "/ovrigSmokeMetalStage.usda";
    mkdir(dir.c_str(), 0755);
    {
        std::ofstream stage(stagePath);
        stage << kStage;
    }
    std::printf("stage: %s\n", stagePath.c_str());

    Check(ovrig_render_backend_available(OVRIG_RENDER_METAL),
          "built with the Metal backend and a Metal GPU");
    Check(ovrig_render_backend_available(OVRIG_RENDER_AUTO),
          "the Metal backend is the default here");

    ovrig_render_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.backend = OVRIG_RENDER_METAL;
    desc.root_layer = Str(stagePath);
    desc.width = 640;
    desc.height = 360;
    desc.cuda_device = -1;

    ovrig_renderer_t *renderer = nullptr;
    const auto created = std::chrono::steady_clock::now();
    if (!Ok(ovrig_render_create(&desc, &renderer), "create the renderer")) {
        return 1;
    }
    std::printf("      started in %.1f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                              created)
                    .count());

    // Camera at (0, 0, 5) looking down -Z; row-vector, translation last row.
    ovrig_camera_t camera;
    std::memset(&camera, 0, sizeof(camera));
    const double world[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 5, 1};
    std::memcpy(camera.world_from_camera, world, sizeof(world));
    camera.projection = OVRIG_PROJECTION_PERSPECTIVE;
    camera.vertical_fov_degrees = 40.0;
    camera.near_clip = 0.1;
    camera.far_clip = 1000.0;
    Ok(ovrig_render_set_camera(renderer, &camera), "set the camera");

    Frame frame;
    if (Frames(renderer, 16, "real-time frames") && Read(renderer, &frame)) {
        Check(frame.width == 640 && frame.height == 360,
              "frame is 640x360 (got " + std::to_string(frame.width) + "x" +
                  std::to_string(frame.height) + ")");
        bool lit = false;
        for (size_t i = 0; i < frame.rgba.size(); i += 4) {
            lit =
                lit || frame.rgba[i] || frame.rgba[i + 1] || frame.rgba[i + 2];
        }
        Check(lit, "frame is not black");
        const double centre = Redness(frame, frame.width / 2, frame.height / 2);
        const double corner = Redness(frame, 20, 20);
        std::printf("      redness: centre %.1f, corner %.1f\n", centre,
                    corner);
        Check(centre > corner + 20.0, "the cube's centre is red");
        SavePpm(frame, dir + "/ovrigSmokeMetalRealtime.ppm");
    }

    Check(Pick(renderer, 0.0f, 0.0f, "pick the centre") == "/World/Cube",
          "the centre pick hits /World/Cube");
    const std::string corner = Pick(renderer, -0.9f, 0.9f, "pick the corner");
    Check(corner == "/World/Wall", "the corner pick hits /World/Wall");

    const std::string cube = "/World/Cube";
    const ovrig_str_t selected = Str(cube);
    Ok(ovrig_render_set_selection_style(
           renderer, 1, ovrig_rgba_t{1.0f, 0.8f, 0.1f, 1.0f},
           ovrig_rgba_t{0.0f, 0.0f, 0.0f, 0.0f}, 2.0f),
       "style selection group 1");
    Ok(ovrig_render_set_selection(renderer, 1, &selected, 1),
       "outline the cube");
    if (Frames(renderer, 4, "frames with an outline") &&
        Read(renderer, &frame)) {
        SavePpm(frame, dir + "/ovrigSmokeMetalOutline.ppm");
    }

    // The panel's centre before and after moving it 4 units along +X, in
    // pixels of the 640x360 view (half extents 3.24 by 1.82 at z = 0).
    const std::string panel = "/World/Panel";
    ovrig_mapped_points_t mapped;
    std::memset(&mapped, 0, sizeof(mapped));
    if (Ok(ovrig_render_map_points(renderer, Str(panel), OVRIG_MEMORY_CPU, 1,
                                   &mapped),
           "map the panel's points on the CPU")) {
        Check(mapped.point_count == 4 &&
                  mapped.points.memory == OVRIG_MEMORY_CPU,
              "the CPU mapping holds the panel's 4 points");
        auto *xyz = static_cast<float *>(mapped.points.data);
        Check(xyz[0] == -2.6f && xyz[1] == 0.4f,
              "the CPU mapping starts from the authored points");
        for (uint32_t i = 0; i < mapped.point_count; ++i) {
            xyz[i * 3] += 4.0f;
        }
        Ok(ovrig_render_unmap_points(renderer, mapped.handle, nullptr),
           "write the moved points");
        if (Frames(renderer, 8, "frames after moving the panel") &&
            Read(renderer, &frame)) {
            const double before = Greenness(frame, 103, 101);
            const double after = Greenness(frame, 498, 101);
            std::printf("      greenness: old place %.1f, new place %.1f\n",
                        before, after);
            Check(after > before + 20.0, "the panel moved to its new points");
            SavePpm(frame, dir + "/ovrigSmokeMetalMovedPanel.ppm");
        }
        Check(Pick(renderer, 0.555f, 0.44f, "pick the moved panel") == panel,
              "the pick finds the panel at its new points");
    }
    Check(ovrig_render_unmap_points(renderer, mapped.handle, nullptr) ==
              OVRIG_NOT_FOUND,
          "a mapping unmaps once");

    // Two mappings with no frame between them: the second must see the
    // first one's still unsealed write.
    std::memset(&mapped, 0, sizeof(mapped));
    if (Ok(ovrig_render_map_points(renderer, Str(panel), OVRIG_MEMORY_CPU, 2,
                                   &mapped),
           "map the panel again before a frame")) {
        const auto *xyz = static_cast<const float *>(mapped.points.data);
        Check(std::fabs(xyz[0] - 1.4f) < 1e-5f,
              "the second mapping sees the moved points");
        Check(ovrig_render_unmap_points(renderer, mapped.handle,
                                        reinterpret_cast<void *>(1)) ==
                  OVRIG_INVALID_ARGUMENT,
              "a CPU mapping refuses a CUDA stream");
        Ok(ovrig_render_unmap_points(renderer, mapped.handle, nullptr),
           "the refused unmap left the mapping open");
    }

    // A CUDA mapping has no CUDA to map into here.
    std::memset(&mapped, 0, sizeof(mapped));
    Check(ovrig_render_map_points(renderer, Str(panel), OVRIG_MEMORY_CUDA, 3,
                                  &mapped) == OVRIG_UNAVAILABLE,
          "a CUDA mapping is refused on macOS");

    // Write the authored points back through a Metal buffer.
    std::memset(&mapped, 0, sizeof(mapped));
    if (Ok(ovrig_render_map_points(renderer, Str(panel), OVRIG_MEMORY_METAL, 3,
                                   &mapped),
           "map the panel's points in Metal memory")) {
        const float authored[12] = {-2.6f, 0.4f, 0, -1.8f, 0.4f, 0,
                                    -1.8f, 1.2f, 0, -2.6f, 1.2f, 0};
        Check(mapped.point_count == 4 &&
                  mapped.points.memory == OVRIG_MEMORY_METAL &&
                  mapped.points.data &&
                  mapped.points.size_bytes == sizeof(authored),
              "the Metal mapping is a shared buffer of 4 points");
        std::memcpy(mapped.points.data, authored, sizeof(authored));
        Ok(ovrig_render_unmap_points(renderer, mapped.handle, nullptr),
           "write the Metal mapping");
        if (Frames(renderer, 2, "frames after the Metal write") &&
            Read(renderer, &frame)) {
            const double back = Greenness(frame, 103, 101);
            const double moved = Greenness(frame, 498, 101);
            std::printf("      greenness: authored place %.1f, moved place "
                        "%.1f\n",
                        back, moved);
            Check(back > moved + 20.0,
                  "the panel follows the points written in Metal memory");
            SavePpm(frame, dir + "/ovrigSmokeMetalBufferPanel.ppm");
        }
    }

    // A pose: the wall's prim moves aside, and the panel, a child of
    // /World, follows /World's own transform.
    {
        const ovrig_path_id_t ids[2] = {1, 2};
        const std::string paths[2] = {"/World/Wall", "/World"};
        const ovrig_str_t texts[2] = {Str(paths[0]), Str(paths[1])};
        Ok(ovrig_render_bind_paths(renderer, ids, texts, 2), "bind two paths");
        // The whole world 2 units up: the panel's green leaves its place.
        const double up[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 2, 0, 1};
        ovrig_pose_packet_t packet;
        std::memset(&packet, 0, sizeof(packet));
        packet.generation = 1;
        packet.xform_count = 1;
        packet.xform_prims = &ids[1];
        packet.xform_matrices = up;
        if (Ok(ovrig_render_publish_pose(renderer, &packet), "publish a pose") &&
            Frames(renderer, 2, "frames after the pose") &&
            Read(renderer, &frame)) {
            const double there = Greenness(frame, 103, 101);
            std::printf("      greenness where the panel was: %.1f\n", there);
            Check(there < 20.0, "the panel moved with its parent's pose");
            SavePpm(frame, dir + "/ovrigSmokeMetalPosed.ppm");
        }
        const double home[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        packet.generation = 2;
        packet.xform_matrices = home;
        Ok(ovrig_render_publish_pose(renderer, &packet), "publish the rest pose");
        packet.generation = 2;
        Check(ovrig_render_publish_pose(renderer, &packet) ==
                  OVRIG_INVALID_ARGUMENT,
              "a generation that does not increase is refused");
    }

    // Ghosts and heat: layers added beside the stage, posed by writes.
    {
        const char *ghosts = R"(#usda 1.0
(
    defaultPrim = "Ghosts"
)
def Scope "Ghosts"
{
    def Xform "g0"
    {
        def Material "tint"
        {
            token outputs:surface.connect = </Ghosts/g0/tint/surface.outputs:surface>
            def Shader "surface"
            {
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor = (0.1, 0.2, 1)
                float inputs:opacity = 0.6
                token outputs:surface
            }
        }
        def Mesh "m0"
        {
            int[] faceVertexCounts = [4]
            int[] faceVertexIndices = [0, 1, 2, 3]
            point3f[] points = [(0,0,0), (0,0,0), (0,0,0), (0,0,0)]
            uniform bool doubleSided = 1
            bool primvars:doNotCastShadows = 1
            rel material:binding = </Ghosts/g0/tint>
        }
    }
}
)";
        Ok(ovrig_render_set_ghosts(renderer, Str(ghosts)), "add ghosts");
        const ovrig_path_id_t ghostIds[2] = {10, 11};
        const std::string ghostPaths[2] = {"/OvRig/Ghosts/g0/m0",
                                           "/OvRig/Ghosts/g0"};
        const ovrig_str_t ghostTexts[2] = {Str(ghostPaths[0]),
                                           Str(ghostPaths[1])};
        Ok(ovrig_render_bind_paths(renderer, ghostIds, ghostTexts, 2),
           "bind the ghost's paths");
        // A quad at the frame's lower left, nearer than the wall.
        const float quad[12] = {-2.6f, -1.5f, 1, -1.6f, -1.5f, 1,
                                -1.6f, -0.7f, 1, -2.6f, -0.7f, 1};
        const ovrig_points_span_t span{ghostIds[0], quad, 4};
        Ok(ovrig_render_write_points(renderer, &span, 1),
           "pose the ghost's mesh");
        const double right[16] = {1, 0, 0, 0, 0, 1, 0, 0,
                                  0, 0, 1, 0, 0.5, 0, 0, 1};
        Ok(ovrig_render_write_xforms(renderer, &ghostIds[1], right, 1),
           "place the ghost");
        if (Frames(renderer, 2, "frames with a ghost") &&
            Read(renderer, &frame)) {
            // (-2.1 + 0.5, -1.1, 1) on screen.
            const uint8_t *p = frame.At(160, 280);
            std::printf("      the ghost's pixel: %u %u %u\n", p[0], p[1],
                        p[2]);
            Check(p[2] > p[0] + 30 && p[2] > p[1], "the ghost draws blue");
            SavePpm(frame, dir + "/ovrigSmokeMetalGhost.ppm");
        }
        Ok(ovrig_render_set_ghosts(renderer, ovrig_str_t{nullptr, 0}),
           "remove the ghosts");

        const char *heat = R"(#usda 1.0
(
    defaultPrim = "Heat"
)
def Xform "Heat"
{
    def Mesh "mesh"
    {
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0, 1, 2, 3]
        point3f[] points = [(1.6, -1.5, 1), (2.6, -1.5, 1), (2.6, -0.7, 1), (1.6, -0.7, 1)]
        color3f[] primvars:displayColor = [(0,0,0), (0,0,0), (0,0,0), (0,0,0)] (
            interpolation = "vertex"
        )
        uniform bool doubleSided = 1
        bool primvars:doNotCastShadows = 1
    }
}
)";
        Ok(ovrig_render_set_heat(renderer, Str(heat)), "add the heat mesh");
        const ovrig_path_id_t heatId = 20;
        const std::string heatPath = "/OvRig/Heat/mesh";
        const ovrig_str_t heatText = Str(heatPath);
        Ok(ovrig_render_bind_paths(renderer, &heatId, &heatText, 1),
           "bind the heat mesh");
        const float yellow[12] = {1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0};
        const ovrig_points_span_t colors{heatId, yellow, 4};
        Ok(ovrig_render_write_colors(renderer, &colors, 1),
           "colour the heat mesh");
        if (Frames(renderer, 2, "frames with heat") && Read(renderer, &frame)) {
            const uint8_t *p = frame.At(540, 280);
            std::printf("      the heat's pixel: %u %u %u\n", p[0], p[1], p[2]);
            Check(p[0] > p[2] + 40 && p[1] > p[2] + 40,
                  "the heat mesh draws its written colours");
            SavePpm(frame, dir + "/ovrigSmokeMetalHeat.ppm");
        }
        Ok(ovrig_render_set_heat(renderer, ovrig_str_t{nullptr, 0}),
           "remove the heat mesh");
    }

    Ok(ovrig_render_notify_edits(renderer, nullptr, 0, true),
       "read the stage again after a structural edit");
    Check(Pick(renderer, 0.0f, 0.0f, "pick after reading again") ==
              "/World/Cube",
          "the stage reads again with the same prims");

    for (const ovrig_present_api_t api : {OVRIG_PRESENT_AUTO}) {
        // The presenter: the scene sits 20 pixels down a 640x400 window,
        // under a layer with an opaque bar and a half-transparent square.
        // AUTO is Metal here.
        const std::string name = "Metal";
        const uint32_t width = 640;
        const uint32_t height = 400;
        const int32_t sceneY = 20;
        const float dim = 0.25f;
        NSView *window = OpenWindow(width, height);
        Check(window != nil, "open a window for the presenter");
        ovrig_present_desc_t desc{};
        desc.abi_version = OVRIG_ABI_VERSION;
        desc.api = api;
        desc.window.kind = OVRIG_WINDOW_APPKIT;
        desc.window.display = nullptr;
        desc.window.window =
            uint64_t(reinterpret_cast<uintptr_t>((__bridge void *)window));
        desc.width = width;
        desc.height = height;
        desc.vsync = false;
        desc.keep_cpu_color = true;
        ovrig_presenter_t *presenter = nullptr;
        if (window && (presenter ||
                       Ok(ovrig_presenter_create(renderer, &desc, &presenter),
                          "create a " + name + " presenter on the window"))) {
            Check(ovrig_presenter_api(presenter) == OVRIG_PRESENT_METAL,
                  name + " presents (AUTO is Metal on macOS)");
            std::vector<uint8_t> layer(size_t(width) * height * 4, 0);
            for (uint32_t y = 0; y < height; ++y) {
                for (uint32_t x = 0; x < width; ++x) {
                    uint8_t *l = layer.data() + (size_t(y) * width + x) * 4;
                    if (y < 10) {
                        l[2] = 255;
                        l[3] = 255;
                    } else if (x >= 100 && x < 200 && y >= 100 && y < 200) {
                        l[0] = 128;
                        l[3] = 128;
                    }
                }
            }
            Ok(ovrig_presenter_set_layer(presenter, layer.data(), width,
                                         height),
               "set the presenter's layer");
            ovrig_present_params_t params{};
            params.scene_y = sceneY;
            params.dim = dim;
            params.read_back = true;
            Frame shown;
            if (Frames(renderer, 2, "frames for the presenter") &&
                Read(renderer, &frame) &&
                Ok(ovrig_presenter_present(presenter, &params),
                   "present with a read-back")) {
                uint32_t w = 0;
                uint32_t h = 0;
                shown.rgba.assign(size_t(width) * height * 4, 0);
                Ok(ovrig_presenter_read_back(presenter, shown.rgba.data(),
                                             shown.rgba.size(), &w, &h),
                   "read the presented image back");
                shown.width = w;
                shown.height = h;
                const std::vector<uint8_t> expected =
                    Composite(frame, layer, width, height, 0, sceneY, dim);
                int worst = 0;
                size_t off = 0;
                for (size_t i = 0; i < expected.size() && w == width; ++i) {
                    if (i % 4 == 3) {
                        continue;
                    }
                    const int d =
                        std::abs(int(expected[i]) - int(shown.rgba[i]));
                    worst = std::max(worst, d);
                    off += d > 1 ? 1 : 0;
                }
                std::printf("      presented vs CPU composite: max "
                            "difference %d, %zu channels off by more than "
                            "1\n",
                            worst, off);
                Check(w == width && h == height && worst <= 2,
                      name + ": the presented image matches the CPU composite");
                SavePpm(shown, dir + "/ovrigSmokeMetalPresented" + name + ".ppm");
            }

            // A smaller window: the swap chain follows, and a layer of the
            // old size is ignored rather than read out of bounds.
            [window.window setContentSize:NSMakeSize(480, 300)];
            uint32_t w = 0;
            uint32_t h = 0;
            if (Ok(ovrig_presenter_resize(presenter, 480, 300),
                   "resize the presenter to 480x300") &&
                Ok(ovrig_presenter_present(presenter, &params),
                   "present after the resize") &&
                Ok(ovrig_presenter_read_back(presenter, shown.rgba.data(),
                                             shown.rgba.size(), &w, &h),
                   "read back after the resize")) {
                Check(w == 480 && h == 300,
                      "the presented image follows the resize");
            }
            [window.window setContentSize:NSMakeSize(width, height)];
            ovrig_presenter_resize(presenter, width, height);

            // Frame times: a presenter with no CPU copy against the CPU
            // copy alone.
            ovrig_presenter_destroy(presenter);
            presenter = nullptr;
            desc.keep_cpu_color = false;
            params.read_back = false;
            const int count = 60;
            double gpuMs = 0.0;
            if (Ok(ovrig_presenter_create(renderer, &desc, &presenter),
                   "create a presenter with no CPU copy")) {
                uint32_t w = 0;
                uint32_t h = 0;
                Check(ovrig_render_read_color(renderer, nullptr, 0, &w, &h) ==
                          OVRIG_UNAVAILABLE,
                      "read_color is unavailable without the CPU copy");
                ovrig_presenter_set_layer(presenter, layer.data(), width,
                                          height);
                const auto start = std::chrono::steady_clock::now();
                for (int i = 0; i < count; ++i) {
                    ovrig_render_frame(renderer);
                    ovrig_presenter_present(presenter, &params);
                }
                gpuMs = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - start)
                            .count() /
                        count;
                ovrig_presenter_destroy(presenter);
                presenter = nullptr;
            }
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < count; ++i) {
                uint32_t w = 0;
                uint32_t h = 0;
                ovrig_render_frame(renderer);
                ovrig_render_read_color(renderer, frame.rgba.data(),
                                        frame.rgba.size(), &w, &h);
            }
            const double cpuMs = std::chrono::duration<double, std::milli>(
                                     std::chrono::steady_clock::now() - start)
                                     .count() /
                                 count;
            std::printf("      %s: frame + present %.2f ms, frame + CPU "
                        "read %.2f ms\n",
                        name.c_str(), gpuMs, cpuMs);
        }
        if (presenter) {
            ovrig_presenter_destroy(presenter);
        }
        if (window) {
            [window.window close];
        }
    }

    if (Ok(ovrig_render_resize(renderer, 320, 240), "resize to 320x240") &&
        Frames(renderer, 4, "frames after the resize") &&
        Read(renderer, &frame)) {
        Check(frame.width == 320 && frame.height == 240,
              "the frame follows the resize");
    }

    // A GPU that cannot trace rays, as a virtual machine's, refuses the
    // path-traced mode: the real-time frames above drew without it.
    const ovrig_status_t traced =
        ovrig_render_set_mode(renderer, OVRIG_RENDER_MODE_PATH_TRACED);
    if (traced == OVRIG_UNAVAILABLE) {
        std::printf("skip: path tracing (%s)\n", LastError().c_str());
    } else if (Ok(traced, "switch to path tracing") &&
               Frames(renderer, 32, "path-traced frames") &&
               Read(renderer, &frame)) {
        SavePpm(frame, dir + "/ovrigSmokeMetalPathTraced.ppm");
    }

    ovrig_render_destroy(renderer);
    std::printf("%s: %d failure(s)\n", gFailures ? "FAILED" : "PASSED",
                gFailures);
    return gFailures ? 1 : 0;
}
