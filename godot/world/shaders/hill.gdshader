shader_type spatial;

// Distant hills: a dome pushed in and out by noise so the skyline is uneven,
// coloured as meadow with darker patches of forest. Scenery only.

uniform sampler2D noise : repeat_enable, filter_linear_mipmap;
uniform vec3 meadow : source_color = vec3(0.30, 0.42, 0.24);
uniform vec3 forest : source_color = vec3(0.12, 0.24, 0.14);
uniform vec3 dry : source_color = vec3(0.45, 0.44, 0.28);

varying vec3 world_position;

void vertex() {
	vec3 world = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
	float broad = textureLod(noise, world.xz * 0.0011, 0.0).r;
	float ridges = textureLod(noise, world.xz * 0.0042 + vec2(0.3, 0.6), 0.0).r;
	if (VERTEX.y > 0.0) {
		VERTEX.y *= 0.55 + 0.75 * broad + 0.3 * (ridges - 0.5);
	}
	world_position = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

void fragment() {
	vec2 p = world_position.xz;
	float woods = smoothstep(0.46, 0.58, texture(noise, p * 0.0045).r);
	float canopy = texture(noise, p * 0.06).r;
	vec3 color = mix(meadow, dry, smoothstep(0.55, 0.8, texture(noise, p * 0.002 + vec2(0.5, 0.1)).r) * 0.6);
	color = mix(color, forest * (0.75 + 0.5 * canopy), woods);
	ALBEDO = color;
	ROUGHNESS = 1.0;
}
