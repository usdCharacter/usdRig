#version 450
// out = layer.rgb + (1 - layer.a) * base, with base the scene darkened by
// dim inside its rectangle and black outside (ovrig/render.h).
layout(set = 0, binding = 0) uniform sampler2D scene;
layout(set = 0, binding = 1) uniform sampler2D layerImage;
layout(push_constant) uniform Params
{
    ivec2 sceneOrigin;
    ivec2 sceneSize;
    ivec2 layerSize;
    float dim;
}
params;
layout(location = 0) out vec4 color;

void main()
{
    ivec2 p = ivec2(gl_FragCoord.xy);
    ivec2 s = p - params.sceneOrigin;
    vec3 base = vec3(0.0);
    if (all(greaterThanEqual(s, ivec2(0))) && all(lessThan(s, params.sceneSize))) {
        base = texelFetch(scene, s, 0).rgb * (1.0 - params.dim);
    }
    vec4 over = vec4(0.0);
    if (all(lessThan(p, params.layerSize))) {
        over = texelFetch(layerImage, p, 0);
    }
    color = vec4(over.rgb + (1.0 - over.a) * base, 1.0);
}
