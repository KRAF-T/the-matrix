shader_type canvas_item;
render_mode unshaded;

uniform sampler2D sample_0 : filter_nearest, repeat_disable;
uniform sampler2D sample_1 : filter_nearest, repeat_disable;
uniform sampler2D sample_2 : filter_nearest, repeat_disable;
uniform sampler2D sample_3 : filter_nearest, repeat_disable;
uniform sampler2D sample_4 : filter_nearest, repeat_disable;
uniform sampler2D sample_5 : filter_nearest, repeat_disable;
uniform sampler2D sample_6 : filter_nearest, repeat_disable;
uniform float readout_fraction;

// Integral of the piecewise-linear interpolation kernel for one time sample.
float cumulative_weight(float x) {
	float rising = clamp(x + 1.0, 0.0, 1.0);
	float falling = clamp(1.0 - x, 0.0, 1.0);
	return x < 0.0 ? 0.5 * rising * rising : 1.0 - 0.5 * falling * falling;
}

vec3 contribution(sampler2D image, vec2 uv, float index, float start, float end) {
	float weight = cumulative_weight(end - index) - cumulative_weight(start - index);
	return weight * pow(texture(image, uv).rgb, vec3(2.2));
}

void fragment() {
	// The top row starts first; each row integrates over the same exposure time.
	float start = UV.y * readout_fraction * 6.0;
	float end = start + (1.0 - readout_fraction) * 6.0;
	vec3 light = contribution(sample_0, UV, 0.0, start, end)
		+ contribution(sample_1, UV, 1.0, start, end)
		+ contribution(sample_2, UV, 2.0, start, end)
		+ contribution(sample_3, UV, 3.0, start, end)
		+ contribution(sample_4, UV, 4.0, start, end)
		+ contribution(sample_5, UV, 5.0, start, end)
		+ contribution(sample_6, UV, 6.0, start, end);
	COLOR = vec4(pow(light / (end - start), vec3(1.0 / 2.2)), 1.0);
}
