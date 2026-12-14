class_name Obstacles
extends RefCounted

# Solid boxes in the world (gate frames, trees, buildings) and a test for the
# drone, taken as a sphere, touching one. This is a game rule (touch = crash),
# not physics: the flight model itself knows only the flat ground.

var _transforms: Array[Transform3D] = [] # box centre and orientation
var _inverse: Array[Transform3D] = []
var _half: Array[Vector3] = [] # half extents
var _reach: Array[float] = [] # bounding radius


func clear() -> void:
	_transforms.clear()
	_inverse.clear()
	_half.clear()
	_reach.clear()


func add_box(transform: Transform3D, size: Vector3) -> void:
	_transforms.append(transform)
	_inverse.append(transform.affine_inverse())
	_half.append(size * 0.5)
	_reach.append(size.length() * 0.5)


func count() -> int:
	return _half.size()


func box_transform(index: int) -> Transform3D:
	return _transforms[index]


func box_size(index: int) -> Vector3:
	return _half[index] * 2.0


# Whether a sphere of `radius` at `point` touches any box.
func touches(point: Vector3, radius: float) -> bool:
	for i in _half.size():
		if _touches_box(i, point, radius):
			return true
	return false


# Whether the sphere touches a box anywhere along the path p0 -> p1. The path
# is sampled closely enough that a thin bar cannot be jumped in one frame.
func hit_along(p0: Vector3, p1: Vector3, radius: float) -> bool:
	var length := p0.distance_to(p1)
	var middle := (p0 + p1) * 0.5
	var near: Array[int] = []
	for i in _half.size():
		if _transforms[i].origin.distance_to(middle) <= _reach[i] + radius + 0.5 * length:
			near.append(i)
	if near.is_empty():
		return false
	var samples := maxi(1, ceili(length / maxf(0.5 * radius, 0.02)))
	for s in range(1, samples + 1):
		var point := p0.lerp(p1, float(s) / samples)
		for i in near:
			if _touches_box(i, point, radius):
				return true
	return false


# Distance from `point` to the nearest box surface (0 inside one).
func clearance(point: Vector3) -> float:
	var best := INF
	for i in _half.size():
		var local := _inverse[i] * point
		var nearest := local.clamp(-_half[i], _half[i])
		best = minf(best, local.distance_to(nearest))
	return best


func _touches_box(index: int, point: Vector3, radius: float) -> bool:
	var local := _inverse[index] * point
	var nearest := local.clamp(-_half[index], _half[index])
	return local.distance_squared_to(nearest) <= radius * radius
