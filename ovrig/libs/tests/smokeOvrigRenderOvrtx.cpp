// A GPU smoke test of the ovrtx backend, through the render library's C
// header only. It needs an RTX GPU and the ovrtx SDK, so it is built only
// with OVRIG_WITH_OVRTX and CI never runs it.
//
// It writes a small stage (a red cube in front of a grey wall, lit by a
// distant light), renders it from a camera on +Z, and checks that:
//   - the renderer starts and frames complete,
//   - read_color returns a frame of the requested size that is not blank,
//   - the cube's centre is redder than the wall,
//   - a pick at the centre hits the cube and one at the corner hits the wall,
//   - selection outlines, a resize and the path-traced mode do not fail.
// It saves the frames as PPM images beside the stage so a person can look.
//
// Usage: smokeOvrigRenderOvrtx [output directory]
#include "ovrig/render.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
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
    const std::string stagePath = dir + "/ovrigSmokeStage.usda";
    {
        std::ofstream stage(stagePath);
        stage << kStage;
    }
    std::printf("stage: %s\n", stagePath.c_str());

    Check(ovrig_render_backend_available(OVRIG_RENDER_OVRTX),
          "built with the ovrtx backend");

    ovrig_render_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.backend = OVRIG_RENDER_OVRTX;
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
        SavePpm(frame, dir + "/ovrigSmokeRealtime.ppm");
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
        SavePpm(frame, dir + "/ovrigSmokeOutline.ppm");
    }

    if (Ok(ovrig_render_resize(renderer, 320, 240), "resize to 320x240") &&
        Frames(renderer, 4, "frames after the resize") &&
        Read(renderer, &frame)) {
        Check(frame.width == 320 && frame.height == 240,
              "the frame follows the resize");
    }

    if (Ok(ovrig_render_set_mode(renderer, OVRIG_RENDER_MODE_PATH_TRACED),
           "switch to path tracing") &&
        Frames(renderer, 32, "path-traced frames") && Read(renderer, &frame)) {
        SavePpm(frame, dir + "/ovrigSmokePathTraced.ppm");
    }

    ovrig_render_destroy(renderer);
    std::printf("%s: %d failure(s)\n", gFailures ? "FAILED" : "PASSED",
                gFailures);
    return gFailures ? 1 : 0;
}
