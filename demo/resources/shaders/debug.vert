#version 330
layout (location = 0) in vec3 position;
layout (location = 1) in vec4 color;

out vec4 frag_color;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

/* 
NDC depth pulls toward the camera - glPolygonOffset doesn't apply to lines.
depth bias keeps lines lying on a surface (e.g. AABB edges on a box) from z-fighting
*/
uniform float depth_bias;

void main()
{
    frag_color = color;
    gl_Position = projection * view * model * vec4(position, 1.0);
    gl_Position.z -= depth_bias * gl_Position.w;
}

