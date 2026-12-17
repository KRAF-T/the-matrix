shader_type canvas_item;
render_mode unshaded;
uniform sampler2D current_image : filter_linear, repeat_disable;
uniform sampler2D previous_image : filter_linear, repeat_disable;
uniform vec2 focal_normalized = vec2(1.0);
uniform vec2 crop_offset = vec2(0.0);
uniform vec2 crop_scale = vec2(1.0);
uniform vec3 radial = vec3(0.0);
uniform vec2 tangential = vec2(0.0);
uniform float exposure_gain = 1.0;
uniform float noise_std = 0.0;
uniform float focus_radius_px = 0.0;
uniform vec2 pixel_size = vec2(0.001);
uniform float readout_s = 0.0;
uniform float exposure_s = 0.0;
uniform float history_interval_s = 0.0;
uniform float random_seed = 0.0;

vec2 distortion(vec2 p) {
    float r2 = dot(p, p);
    float scale = 1.0 + radial.x*r2 + radial.y*r2*r2 + radial.z*r2*r2*r2;
    return p*scale + vec2(2.0*tangential.x*p.x*p.y + tangential.y*(r2+2.0*p.x*p.x),
                           tangential.x*(r2+2.0*p.y*p.y) + 2.0*tangential.y*p.x*p.y);
}
vec3 sample_scene(vec2 uv, float lag) {
    return mix(texture(current_image, uv).rgb, texture(previous_image, uv).rgb, lag);
}
float random_value(vec2 p) {
    return fract(sin(dot(p + random_seed, vec2(12.9898, 78.233))) * 43758.5453);
}
void fragment() {
    // Invert the Brown-Conrady model to sample an undistorted render.
    vec2 target = (crop_offset + UV * crop_scale - vec2(0.5)) / focal_normalized;
    vec2 point = target;
    for (int i = 0; i < 6; i++) { point += target - distortion(point); }
    vec2 uv = point * focal_normalized + vec2(0.5);
    float lag = history_interval_s > 0.0 ? clamp((readout_s * (1.0 - UV.y) + exposure_s * 0.5) / history_interval_s, 0.0, 1.0) : 0.0;
    vec2 step_uv = pixel_size * focus_radius_px;
    vec3 color = sample_scene(uv, lag) * 0.4;
    color += (sample_scene(uv + vec2(step_uv.x, 0.0), lag) + sample_scene(uv - vec2(step_uv.x, 0.0), lag)
           + sample_scene(uv + vec2(0.0, step_uv.y), lag) + sample_scene(uv - vec2(0.0, step_uv.y), lag)) * 0.15;
    float noise = (random_value(FRAGCOORD.xy) + random_value(FRAGCOORD.yx + 31.7) - 1.0) * 2.44949 * noise_std;
    COLOR = vec4(clamp(color * exposure_gain + vec3(noise), vec3(0.0), vec3(1.0)), 1.0);
}
