shader_type spatial;

// A unit box scaled to the building's size, with rows of windows drawn on its
// walls and a darker roof. Colour and window pattern vary per building.

instance uniform vec3 wall_color : source_color = vec3(0.7, 0.68, 0.64);
instance uniform float variant = 0.0;

varying vec3 local_metres; // position on the box, metres, y from the ground up
varying vec3 local_normal;

float hash(vec2 p) {
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

void vertex() {
	vec3 size = vec3(length(MODEL_MATRIX[0].xyz), length(MODEL_MATRIX[1].xyz), length(MODEL_MATRIX[2].xyz));
	local_metres = VERTEX * size + vec3(0.0, 0.5 * size.y, 0.0);
	local_normal = NORMAL;
}

void fragment() {
	vec3 color = wall_color;
	float roughness = 0.9;
	float metallic = 0.0;
	if (local_normal.y > 0.5) {
		color = wall_color * 0.5; // roof
	} else if (abs(local_normal.y) < 0.5) {
		float along = abs(local_normal.x) > 0.5 ? local_metres.z : local_metres.x;
		vec2 cell = vec2(along / 2.4 + 0.5, (local_metres.y - 0.6) / 3.0);
		vec2 in_cell = fract(cell);
		vec2 id = floor(cell);
		float window = step(0.22, in_cell.x) * step(in_cell.x, 0.78) * step(0.3, in_cell.y) * step(in_cell.y, 0.82);
		window *= step(0.0, cell.y); // none below the first floor line
		float tint = hash(id + variant * 17.0);
		vec3 glass = mix(vec3(0.07, 0.10, 0.15), vec3(0.30, 0.42, 0.55), tint);
		color = mix(color * (0.92 + 0.08 * hash(floor(vec2(along, local_metres.y) * 0.8))), glass, window);
		roughness = mix(0.9, 0.12, window);
		metallic = window * 0.4;
		// A door with a pale frame in the middle of the front wall.
		if (local_normal.z > 0.5) {
			float frame = step(abs(local_metres.x), 0.85) * step(local_metres.y, 2.45);
			float door = step(abs(local_metres.x), 0.7) * step(local_metres.y, 2.3);
			color = mix(color, vec3(0.85, 0.84, 0.8), frame);
			color = mix(color, vec3(0.22, 0.13, 0.08), door);
			roughness = mix(roughness, 0.7, frame);
			metallic *= 1.0 - frame;
		}
		// A darker band at the foot of the wall.
		color *= mix(0.75, 1.0, smoothstep(0.3, 0.6, local_metres.y));
	}
	ALBEDO = color;
	ROUGHNESS = roughness;
	METALLIC = metallic;
}
