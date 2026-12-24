# 형상의 표면이 진짜 표면에서 벗어날 수 있는 길이.

"""
    surface_tolerance_m(shape) -> Float64

STEP에서 읽은 입체는 곡면을 삼각형으로 근사하므로 표면이 이만큼 (m) 벗어날 수 있다. 기본 도형은 정확하므로 0이다.
"""
surface_tolerance_m(shape::Shape) = 0.0
surface_tolerance_m(solid::StepSolid) = solid.tolerance_m
surface_tolerance_m(placed::PlacedSolid) = placed.solid.tolerance_m * placed.scale
surface_tolerance_m(union::ShapeUnion) = maximum(surface_tolerance_m, union.shapes)
surface_tolerance_m(difference::ShapeDifference) = max(surface_tolerance_m(difference.base), surface_tolerance_m(difference.removed))
surface_tolerance_m(intersection::ShapeIntersection) = maximum(surface_tolerance_m, intersection.shapes)
surface_tolerance_m(translated::Translated) = surface_tolerance_m(translated.shape)
