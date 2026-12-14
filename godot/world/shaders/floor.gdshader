shader_type spatial;

// Indoor floor: square tiles with thin seams and a slight tint per tile. The
// tiles are a fixed size, which helps to judge distance and height.

uniform float tile = 0.5; // m
uniform vec3 base : source_color = vec3(0.62, 0.60, 0.56);
uniform vec3 seam : source_color = vec3(0.30, 0.29, 0.28);

varying vec3 world_position;

float hash(vec2 p) {
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

void vertex() {
	world_position = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

void fragment() {
	vec2 cell = world_position.xz / tile;
	vec2 in_cell = abs(fract(cell) - 0.5);
	float width = 0.008 / tile + fwidth(cell.x);
	float line = smoothstep(0.5 - width, 0.5 - width * 0.5, max(in_cell.x, in_cell.y));
	vec3 color = base * (0.92 + 0.16 * hash(floor(cell)));
	ALBEDO = mix(color, seam, line);
	ROUGHNESS = mix(0.45, 0.9, line);
}
