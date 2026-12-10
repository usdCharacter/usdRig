#version 450
// A triangle that covers the window; the fragment shader reads both images
// 1:1 with texelFetch.
void main()
{
    vec2 uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
    gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);
}
