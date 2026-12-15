shader_type spatial;

// Walls of an abandoned building: paint in two bands (a darker dado below,
// as in a school corridor), stained and peeling, with damp creeping up from
// the ground. Sampled in world space, so every wall is different.

uniform sampler2D noise : repeat_enable, filter_linear_mipmap;
uniform vec3 paint : source_color = vec3(0.78, 0.76, 0.68);
uniform vec3 dado : source_color = vec3(0.32, 0.45, 0.42);
uniform float dado_height = 1.2; // m; 0 = one colour
uniform vec3 under : source_color = vec3(0.60, 0.58, 0.55); // plaster, where the paint is gone
uniform vec3 grime : source_color = vec3(0.16, 0.15, 0.12);
uniform vec3 moss : source_color = vec3(0.20, 0.30, 0.14);
uniform float wear = 0.5; // 0 = fresh, 1 = wrecked

varying vec3 world_position;
varying vec3 world_normal;

void vertex() {
	world_position = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
	world_normal = normalize(mat3(MODEL_MATRIX) * NORMAL);
}

void fragment() {
	// A wall is sampled along its length and its height; a flat surface in plan.
	vec3 n = abs(world_normal);
	vec2 p = n.y > 0.5 ? world_position.xz : (n.x > n.z ? world_position.zy : world_position.xy);
	float h = world_position.y;

	float broad = texture(noise, p * 0.045).r;
	float mid = texture(noise, p * 0.19 + vec2(0.31, 0.77)).r;
	float fine = texture(noise, p * 1.3 + vec2(0.11, 0.53)).r;

	vec3 color = (dado_height > 0.0 && n.y < 0.5 && h < dado_height) ? dado : paint;
	color *= 0.88 + 0.24 * mid;
	// Paint flaked off in patches, showing the plaster under it.
	float edge = 0.70 - 0.14 * wear;
	float flaked = smoothstep(edge, edge + 0.03, broad * 0.5 + mid * 0.5);
	color = mix(color, mix(color, under, 0.75) * (0.9 + 0.2 * fine), flaked);
	// Streaks of dirt running down, and damp near the ground.
	float streak = texture(noise, vec2(p.x * 0.9, p.y * 0.06)).r;
	color = mix(color, grime, wear * 0.3 * smoothstep(0.55, 0.85, streak));
	float damp = (1.0 - smoothstep(0.0, 0.9, h)) * step(n.y, 0.5);
	color = mix(color, moss * (0.7 + 0.6 * fine), damp * smoothstep(0.35, 0.6, mid) * wear);
	color *= 1.0 - 0.25 * damp;

	ALBEDO = color;
	ROUGHNESS = 0.95;
}
