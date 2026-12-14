shader_type sky;

// Daytime sky: gradient, sun and a layer of still clouds. The clouds do not
// move, so the sky's lighting contribution is computed once, not every frame.

uniform vec3 top_color : source_color = vec3(0.16, 0.36, 0.74);
uniform vec3 horizon_color : source_color = vec3(0.70, 0.82, 0.93);
uniform vec3 ground_color : source_color = vec3(0.30, 0.37, 0.28);
uniform vec3 cloud_color : source_color = vec3(1.0, 1.0, 1.0);
uniform vec3 cloud_shade : source_color = vec3(0.62, 0.67, 0.76);
uniform sampler2D cloud_noise : repeat_enable, filter_linear_mipmap;
uniform float cloud_cover : hint_range(0.0, 1.0) = 0.5;
uniform float cloud_scale = 0.05;

void sky() {
	vec3 dir = EYEDIR;
	vec3 color = mix(horizon_color, top_color, pow(clamp(dir.y, 0.0, 1.0), 0.5));

	float toward_sun = LIGHT0_ENABLED ? max(dot(dir, LIGHT0_DIRECTION), 0.0) : 0.0;
	// Warm haze around the sun, then the disc itself.
	color += LIGHT0_COLOR * 0.22 * pow(toward_sun, 12.0);
	color += LIGHT0_COLOR * 6.0 * smoothstep(0.9994, 0.9998, toward_sun);

	if (dir.y > 0.0) {
		// Clouds on a flat layer overhead; they thin out towards the horizon.
		vec2 uv = dir.xz / (dir.y + 0.12) * cloud_scale;
		float shape = texture(cloud_noise, uv).r * 0.65 + texture(cloud_noise, uv * 3.1 + vec2(0.37, 0.11)).r * 0.35;
		float edge = 1.0 - cloud_cover;
		float amount = smoothstep(edge, edge + 0.22, shape) * smoothstep(0.0, 0.2, dir.y);
		float lit = smoothstep(edge, edge + 0.45, shape);
		vec3 cloud = mix(cloud_color, cloud_shade, lit * 0.8) + LIGHT0_COLOR * 0.25 * pow(toward_sun, 6.0);
		color = mix(color, cloud, amount * 0.92);
	} else {
		color = mix(horizon_color, ground_color, clamp(-dir.y * 8.0, 0.0, 1.0));
	}
	COLOR = color;
}
