shader_type spatial;

// Gate frame: diagonal stripes of the gate's colour and white. The colour
// shows race progress (next gate, passed, still to come) and glows.

uniform vec3 color : source_color = vec3(0.85, 0.85, 0.9);
uniform float glow = 0.15;

varying vec3 local_metres;

void vertex() {
	vec3 size = vec3(length(MODEL_MATRIX[0].xyz), length(MODEL_MATRIX[1].xyz), length(MODEL_MATRIX[2].xyz));
	local_metres = VERTEX * size;
}

void fragment() {
	float stripe = step(0.5, fract((local_metres.x + local_metres.y + local_metres.z) * 1.6));
	ALBEDO = mix(color, vec3(0.95), stripe * 0.85);
	EMISSION = color * glow * (1.0 - stripe * 0.6);
	ROUGHNESS = 0.55;
}
