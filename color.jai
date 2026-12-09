#scope_file
Vector_Math :: #import "Math";
#scope_export

// Four float channels with Vector4's layout and arithmetic. Values are not
// implicitly clamped, gamma-corrected or premultiplied. The default is zero RGBA.
// The overlay permits Vector4 conversion without exposing x/y/z/w as members.
RGBA_Color :: struct {
    r, g, b, a: float32;
    #overlay(r) #as vector: Vector4;
}

#assert size_of(RGBA_Color) == size_of(Vector4);
#assert type_info(RGBA_Color).alignment == type_info(Vector4).alignment;

operator + :: inline (a: RGBA_Color, b: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(a.vector + b.vector); }
operator - :: inline (a: RGBA_Color, b: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(a.vector - b.vector); }
operator - :: inline (a: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(a.vector * -1.0); }
operator * :: inline (a: RGBA_Color, b: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(a.vector * b.vector); }
operator * :: inline (a: RGBA_Color, scale: float32) -> RGBA_Color #symmetric { return cast,force(RGBA_Color)(a.vector * scale); }
operator / :: inline (a: RGBA_Color, b: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(a.vector / b.vector); }
operator / :: inline (a: RGBA_Color, scale: float32) -> RGBA_Color { return cast,force(RGBA_Color)(a.vector / scale); }
operator / :: inline (scale: float32, a: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(scale / a.vector); }
operator == :: inline (a: RGBA_Color, b: RGBA_Color) -> bool { return a.vector == b.vector; }

abs :: inline (value: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)Vector_Math.abs(value.vector); }
min :: inline (a: RGBA_Color, b: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)Vector_Math.min(a.vector, b.vector); }
max :: inline (a: RGBA_Color, b: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)Vector_Math.max(a.vector, b.vector); }
saturate :: inline (value: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)Vector_Math.saturate(value.vector); }
clamp :: inline (value: RGBA_Color, minimum: float32, maximum: float32) -> RGBA_Color { return cast,force(RGBA_Color)clamp(value.vector, minimum, maximum); }
lerp :: inline (a: RGBA_Color, b: RGBA_Color, t: float32) -> RGBA_Color { return cast,force(RGBA_Color)Vector_Math.lerp(a.vector, b.vector, t); }
dot_product :: inline (a: RGBA_Color, b: RGBA_Color) -> float32 { return Vector_Math.dot_product(a.vector, b.vector); }
dot :: inline (a: RGBA_Color, b: RGBA_Color) -> float32 { return Vector_Math.dot(a.vector, b.vector); }
length :: inline (value: RGBA_Color) -> float32 { return Vector_Math.length(value.vector); }
length_squared :: inline (value: RGBA_Color) -> float32 { return Vector_Math.length_squared(value.vector); }
distance :: inline (a: RGBA_Color, b: RGBA_Color) -> float32 { return Vector_Math.distance(a.vector, b.vector); }
is_finite :: inline (value: RGBA_Color) -> bool { return is_finite(value.vector); }

normalize :: inline (value: RGBA_Color, epsilon: float32 = 0, fallback: RGBA_Color = .{}) -> RGBA_Color {
    return cast,force(RGBA_Color)Vector_Math.normalize(value.vector, epsilon, fallback.vector);
}

// Like Math.normalize(*Vector4), mutates the color and returns its prior length.
normalize :: inline (value: *RGBA_Color, epsilon: float32 = 0, fallback: RGBA_Color = .{}) -> float32 {
    return Vector_Math.normalize(*value.vector, epsilon, fallback.vector);
}

multiply :: inline (matrix: Matrix4, value: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)Vector_Math.multiply(matrix, value.vector); }
operator * :: inline (matrix: Matrix4, value: RGBA_Color) -> RGBA_Color { return cast,force(RGBA_Color)(matrix * value.vector); }
multiply :: inline (matrix: Matrix4x3, value: RGBA_Color) -> Vector3 { return Vector_Math.multiply(matrix, value.vector); }
operator * :: inline (matrix: Matrix4x3, value: RGBA_Color) -> Vector3 { return matrix * value.vector; }
