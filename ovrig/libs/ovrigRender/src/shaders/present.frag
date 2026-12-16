#version 450
// out = layer.rgb + (1 - layer.a) * base, with base the scene darkened by
// dim inside its rectangle and black outside (ovrig/render.h). Under glass
// (ovrig_presenter_set_glass) the scene is read through the lens instead:
// shifted, frosted by a 64-tap Gaussian disc and mixed with the sharp
// scene, its red and blue read a little apart. Matches presenterD3D12.cpp.
layout(set = 0, binding = 0) uniform sampler2D scene;
layout(set = 0, binding = 1) uniform sampler2D layerImage;
layout(set = 0, binding = 2) uniform sampler2D glass;
layout(push_constant) uniform Params
{
    ivec2 sceneOrigin;
    ivec2 sceneSize;
    ivec2 layerSize;
    ivec2 glassOrigin;
    ivec2 glassSize;
    float dim;
}
params;
layout(location = 0) out vec4 color;

const int kTaps = 64;
const float kSigma = 6.0;
const float kChroma = 0.045;

vec3 frost(vec2 at, vec2 texel)
{
    vec3 sum = vec3(0.0);
    float total = 0.0;
    for (int i = 0; i < kTaps; ++i) {
        float r = 2.4 * kSigma * sqrt((float(i) + 0.5) / float(kTaps));
        float a = float(i) * 2.39996323;
        float w = exp(-r * r / (2.0 * kSigma * kSigma));
        vec2 o = r * vec2(cos(a), sin(a));
        sum += w * textureLod(scene, (at + o) * texel, 0.0).rgb;
        total += w;
    }
    return sum / total;
}

vec3 read(vec2 at, vec2 texel)
{
    return textureLod(scene, at * texel, 0.0).rgb;
}

void main()
{
    ivec2 p = ivec2(gl_FragCoord.xy);
    ivec2 s = p - params.sceneOrigin;
    vec3 base = vec3(0.0);
    if (all(greaterThanEqual(s, ivec2(0))) && all(lessThan(s, params.sceneSize))) {
        base = texelFetch(scene, s, 0).rgb;
        ivec2 g = p - params.glassOrigin;
        if (all(greaterThanEqual(g, ivec2(0))) && all(lessThan(g, params.glassSize))) {
            vec4 m = texelFetch(glass, g, 0);
            if (m.a > 0.0) {
                vec2 texel = 1.0 / vec2(params.sceneSize);
                vec2 shift = (round(m.rg * 255.0) - 128.0) * 0.25;
                vec2 at = vec2(s) + 0.5;
                vec3 lensed = frost(at + shift, texel);
                if (m.b < 0.999) {
                    vec3 sharp = vec3(read(at + shift * (1.0 + kChroma), texel).r,
                                      read(at + shift, texel).g,
                                      read(at + shift * (1.0 - kChroma), texel).b);
                    lensed = mix(sharp, lensed, m.b);
                }
                base = mix(base, lensed, m.a);
            }
        }
        base *= 1.0 - params.dim;
    }
    vec4 over = vec4(0.0);
    if (all(lessThan(p, params.layerSize))) {
        over = texelFetch(layerImage, p, 0);
    }
    color = vec4(over.rgb + (1.0 - over.a) * base, 1.0);
}
