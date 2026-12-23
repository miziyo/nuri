# 재질 표: 구조와 열전도 해석에 쓰는 값과 그 출처.

"""
    Material(name, text, youngs_modulus_pa, poisson_ratio, density_kg_m3, yield_strength_pa, limits, source, conductivity_w_mk, specific_heat_j_kgk, heat_source)

재질 하나. `yield_strength_pa`는 규격이 보장하는 가장 작은 값이다 (평균값이 아니다). `limits`는 그 값이 맞는 두께나 상태다.
열전도율과 비열은 20 °C의 값이고, 그 출처는 `heat_source`다.
"""
struct Material
    name::String
    text::String
    youngs_modulus_pa::Float64
    poisson_ratio::Float64
    density_kg_m3::Float64
    yield_strength_pa::Float64
    limits::String
    source::String
    conductivity_w_mk::Float64
    specific_heat_j_kgk::Float64
    heat_source::String
end

const STEEL_SOURCE = "EN 1993-1-1 표 3.1 (항복 강도), 3.2.6 (E, ν)"
const STEEL_HEAT_SOURCE = "EN 1993-1-2 3.4.1 (탄소강의 식에 20 °C를 넣은 값)"
const STAINLESS_HEAT_SOURCE = "EN 10088-1 부록 E"
const STAINLESS_SOURCE = "EN 10088-2 (항복 강도), EN 1993-1-4 2.1.3 (E, ν)"

# 항복 강도가 없는 재질 (주철 같은 취성 재료)은 넣지 않는다. von Mises 응력과 항복 강도로 판정할 수 없다.
const MATERIALS = [
    Material("S235", "구조용 강 S235 (SS400과 비슷함)", 210e9, 0.3, 7850.0, 235e6, "두께 40 mm까지", STEEL_SOURCE, 53.3, 440.0, STEEL_HEAT_SOURCE),
    Material("S355", "구조용 강 S355", 210e9, 0.3, 7850.0, 355e6, "두께 40 mm까지", STEEL_SOURCE, 53.3, 440.0, STEEL_HEAT_SOURCE),
    Material("1.4301", "스테인리스강 304", 200e9, 0.3, 7900.0, 210e6, "열간 압연 판, 두께 75 mm까지", STAINLESS_SOURCE, 15.0, 500.0, STAINLESS_HEAT_SOURCE),
    Material("1.4404", "스테인리스강 316L", 200e9, 0.3, 8000.0, 220e6, "열간 압연 판, 두께 75 mm까지", STAINLESS_SOURCE, 15.0, 500.0, STAINLESS_HEAT_SOURCE),
    Material("6061-T6", "알루미늄 6061-T6", 68.9e9, 0.33, 2700.0, 240e6, "용접하지 않은 곳", "ASTM B209의 최소 항복 강도 35 ksi, ASM 자료집 (E, ν, 밀도)", 167.0, 896.0, "ASM 자료집"),
    Material("Ti-6Al-4V", "티타늄 5종 (풀림)", 113.8e9, 0.342, 4430.0, 828e6, "풀림 처리한 판", "ASTM B265의 최소 항복 강도, ASM 자료집 (E, ν, 밀도)", 6.7, 526.0, "ASM 자료집"),
]

function material_list(project::Project, input)
    search = lowercase(get(input, "search", ""))
    found = [entry for entry in MATERIALS if occursin(search, lowercase("$(entry.name) $(entry.text)"))]
    return record("materials" => [material_record(entry) for entry in found],
                  "note" => "20 °C의 값이다. 항복 강도는 규격의 최소값이다. 제품의 성적서가 있으면 그 값을 쓴다. 구조 해석은 case 칸을, 열전도 해석은 heat_case 칸을 케이스의 [material]에 그대로 적는다.")
end

function material_record(entry::Material)
    keys = record("name" => entry.name, "youngs_modulus" => entry.youngs_modulus_pa, "poisson_ratio" => entry.poisson_ratio,
                  "density" => entry.density_kg_m3, "yield_strength" => entry.yield_strength_pa)
    heat_keys = record("name" => entry.name, "conductivity" => entry.conductivity_w_mk, "density" => entry.density_kg_m3, "specific_heat" => entry.specific_heat_j_kgk)
    return record("name" => entry.name, "description" => entry.text, "case" => keys, "limits" => entry.limits, "source" => entry.source, "heat_case" => heat_keys, "heat_source" => entry.heat_source)
end
