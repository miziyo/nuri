# 닫힌 STL은 체적과 표면을 같은 칸 분할에서 가져온다.
# 지지 평면의 연장선과 내부 분할면에는 경계조건을 부과하지 않는다.
function element_quadrature(shell::ClosedSTL, corner::Point3, h::Float64;
                            subdivisions::Integer=1, partitions=ImplicitRegion[])
    if subdivisions!=1 || !isempty(partitions)
        throw(ArgumentError("폐합 STL은 요소 내부 추가 분할과 영역별 경계 분할을 지원하지 않습니다"))
    end
    cell = NuriGrid3D.stl_cell(shell,corner,h)
    rule = ElementQuadrature()
    if cell.full
        add_gauss_cube!(rule,(0.0,0.0,0.0),1.0,h)
    else
        for tetrahedron in cell.tetrahedra
            add_tetrahedron!(rule,tetrahedron...,h)
        end
    end
    for (triangle,normal) in cell.boundary
        add_triangle!(rule,triangle...,normal,h)
    end
    return rule
end
