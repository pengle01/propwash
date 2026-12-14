shader_type spatial;

// Grass field: colour from noise at three scales (large patches, mid mottling,
// fine grain) sampled in world space, with worn earth patches. The fine grain
// gives a sense of speed and height close to the ground.

uniform sampler2D noise : repeat_enable, filter_linear_mipmap_anisotropic;
uniform sampler2D bumps : repeat_enable, filter_linear_mipmap_anisotropic, hint_normal;
uniform vec3 grass_dark : source_color = vec3(0.13, 0.27, 0.10);
uniform vec3 grass_light : source_color = vec3(0.36, 0.50, 0.20);
uniform vec3 grass_dry : source_color = vec3(0.50, 0.50, 0.26);
uniform vec3 earth : source_color = vec3(0.36, 0.28, 0.19);

varying vec3 world_position;

void vertex() {
	world_position = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

void fragment() {
	vec2 p = world_position.xz;
	float patches = texture(noise, p * 0.004).r;
	float mottle = texture(noise, p * 0.031 + vec2(0.4, 0.7)).r;
	float grain = texture(noise, p * 0.37).r;
	float fine = texture(noise, p * 2.3 + vec2(0.2, 0.9)).r;

	vec3 color = mix(grass_dark, grass_light, clamp(mottle * 0.7 + grain * 0.5 - 0.1, 0.0, 1.0));
	color = mix(color, grass_dry, smoothstep(0.55, 0.8, patches) * 0.6);
	color = mix(color, earth, smoothstep(0.66, 0.74, mottle * 0.6 + patches * 0.5) * 0.75);
	// Fine grain only up close; it would shimmer far away.
	float near = 1.0 - smoothstep(15.0, 70.0, length(VERTEX));
	color *= mix(1.0, 0.72 + 0.56 * fine, near);

	// Soft, still cloud shadows drifting across the field.
	color *= 1.0 - 0.22 * smoothstep(0.5, 0.72, texture(noise, p * 0.0017 + vec2(0.13, 0.57)).r);

	ALBEDO = color;
	ROUGHNESS = 0.95;
	NORMAL_MAP = texture(bumps, p * 0.21).rgb;
	NORMAL_MAP_DEPTH = 0.9 * near + 0.15;
}
