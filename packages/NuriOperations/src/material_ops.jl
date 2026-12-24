# 재질 표와 유체 표: 구조, 열전도, 유동 해석에 쓰는 값과 그 출처.

"""
    Material(name, text, youngs_modulus_pa, poisson_ratio, density_kg_m3, yield_strength_pa, tensile_strength_pa, fatigue_group, limits, source, conductivity_w_mk, specific_heat_j_kgk, heat_source, thermal_expansion_1_k)

재질 하나. `yield_strength_pa`와 `tensile_strength_pa`는 규격이 보장하는 가장 작은 값이다 (평균값이 아니다).
`fatigue_group`은 피로 강도를 구하는 재질 묶음의 이름이다 (`FATIGUE_GROUPS`). 그 식이 맞지 않는 재질은 빈 글이다. `limits`는 그 값이 맞는 두께나 상태다.
열전도율과 비열은 20 °C의 값이고, 그 출처는 `heat_source`다. `thermal_expansion_1_k`는 20 °C와 100 °C 사이의 평균 선팽창 계수이고, 그 출처는 `source`다.
"""
struct Material
    name::String
    text::String
    youngs_modulus_pa::Float64
    poisson_ratio::Float64
    density_kg_m3::Float64
    yield_strength_pa::Float64
    tensile_strength_pa::Float64
    fatigue_group::String
    limits::String
    source::String
    conductivity_w_mk::Float64
    specific_heat_j_kgk::Float64
    heat_source::String
    thermal_expansion_1_k::Float64
end

const STEEL_SOURCE = "EN 1993-1-1 표 3.1 (항복 강도), 3.2.6 (E, ν, 선팽창 계수), EN 10025-2 (인장 강도)"
const STEEL_HEAT_SOURCE = "EN 1993-1-2 3.4.1 (탄소강의 식에 20 °C를 넣은 값)"
const STAINLESS_HEAT_SOURCE = "EN 10088-1 부록 E"
const STAINLESS_SOURCE = "EN 10088-2 (항복 강도, 인장 강도), EN 1993-1-4 2.1.3 (E, ν), EN 10088-1 부록 E (선팽창 계수)"

# 항복 강도가 없는 재질 (주철 같은 취성 재료)은 넣지 않는다. von Mises 응력과 항복 강도로 판정할 수 없다.
const MATERIALS = [
    Material("S235", "구조용 강 S235 (SS400과 비슷함)", 210e9, 0.3, 7850.0, 235e6, 360e6, "steel", "두께 40 mm까지", STEEL_SOURCE, 53.3, 440.0, STEEL_HEAT_SOURCE, 12e-6),
    Material("S355", "구조용 강 S355", 210e9, 0.3, 7850.0, 355e6, 470e6, "steel", "두께 40 mm까지", STEEL_SOURCE, 53.3, 440.0, STEEL_HEAT_SOURCE, 12e-6),
    Material("1.4301", "스테인리스강 304", 200e9, 0.3, 7900.0, 210e6, 520e6, "stainless_steel", "열간 압연 판, 두께 75 mm까지", STAINLESS_SOURCE, 15.0, 500.0, STAINLESS_HEAT_SOURCE, 16e-6),
    Material("1.4404", "스테인리스강 316L", 200e9, 0.3, 8000.0, 220e6, 520e6, "stainless_steel", "열간 압연 판, 두께 75 mm까지", STAINLESS_SOURCE, 15.0, 500.0, STAINLESS_HEAT_SOURCE, 16e-6),
    Material("6061-T6", "알루미늄 6061-T6", 68.9e9, 0.33, 2700.0, 240e6, 290e6, "aluminium", "용접하지 않은 곳", "ASTM B209의 최소 항복 강도 35 ksi와 인장 강도 42 ksi, ASM 자료집 (E, ν, 밀도, 선팽창 계수)", 167.0, 896.0, "ASM 자료집", 23.6e-6),
    Material("Ti-6Al-4V", "티타늄 5종 (풀림)", 113.8e9, 0.342, 4430.0, 828e6, 895e6, "", "풀림 처리한 판", "ASTM B265의 최소 항복 강도와 인장 강도, ASM 자료집 (E, ν, 밀도, 선팽창 계수)", 6.7, 526.0, "ASM 자료집", 8.6e-6),
]

function material_list(project::Project, input)
    search = lowercase(get(input, "search", ""))
    found = [entry for entry in MATERIALS if occursin(search, lowercase("$(entry.name) $(entry.text)"))]
    return record("materials" => [material_record(entry) for entry in found],
                  "note" => "20 °C의 값이다 (thermal_expansion은 20~100 °C의 평균). 항복 강도와 인장 강도는 규격의 최소값이다. 제품의 성적서가 있으면 그 값을 쓴다. 구조 해석은 case 칸을, 열전도 해석은 heat_case 칸을 케이스의 [material]에 그대로 적는다.")
end

function material_record(entry::Material)
    keys = record("name" => entry.name, "youngs_modulus" => entry.youngs_modulus_pa, "poisson_ratio" => entry.poisson_ratio,
                  "density" => entry.density_kg_m3, "yield_strength" => entry.yield_strength_pa, "tensile_strength" => entry.tensile_strength_pa, "thermal_expansion" => entry.thermal_expansion_1_k)
    if !isempty(entry.fatigue_group)
        push!(keys, "fatigue_group" => entry.fatigue_group)
    end
    heat_keys = record("name" => entry.name, "conductivity" => entry.conductivity_w_mk, "density" => entry.density_kg_m3, "specific_heat" => entry.specific_heat_j_kgk)
    return record("name" => entry.name, "description" => entry.text, "case" => keys, "limits" => entry.limits, "source" => entry.source, "heat_case" => heat_keys, "heat_source" => entry.heat_source)
end

"""
    Fluid(name, text, density_kg_m3, viscosity_m2_s, conductivity_w_mk, specific_heat_j_kgk, limits, source)

유체 하나. `viscosity_m2_s`는 동점성 계수 (점성 계수 / 밀도)다. `limits`는 그 값이 맞는 온도와 압력이다.
"""
struct Fluid
    name::String
    text::String
    density_kg_m3::Float64
    viscosity_m2_s::Float64
    conductivity_w_mk::Float64
    specific_heat_j_kgk::Float64
    limits::String
    source::String
end

const FLUID_SOURCE = "Çengel, Heat and Mass Transfer의 물성표"

# 점성은 온도에 크게 바뀐다 (물은 20 °C에서 60 °C로 가면 절반이 된다). 그래서 이름에 온도를 적는다.
const FLUIDS = [
    Fluid("water-20C", "물 20 °C", 998.0, 1.004e-6, 0.598, 4182.0, "20 °C, 1기압", "$(FLUID_SOURCE) A-9"),
    Fluid("water-60C", "물 60 °C", 983.3, 4.749e-7, 0.654, 4185.0, "60 °C, 1기압", "$(FLUID_SOURCE) A-9"),
    Fluid("air-20C", "공기 20 °C", 1.204, 1.516e-5, 0.02514, 1007.0, "20 °C, 1기압. 속도가 100 m/s보다 느릴 때", "$(FLUID_SOURCE) A-15"),
    Fluid("engine-oil-20C", "엔진 오일 20 °C", 888.1, 9.429e-4, 0.145, 1881.0, "20 °C, 쓰지 않은 오일", "$(FLUID_SOURCE) A-13"),
]

function fluid_list(project::Project, input)
    search = lowercase(get(input, "search", ""))
    found = [entry for entry in FLUIDS if occursin(search, lowercase("$(entry.name) $(entry.text)"))]
    return record("fluids" => [fluid_record(entry) for entry in found],
                  "note" => "흐름만 풀 때는 case 칸을, 온도도 풀 때는 heat_case 칸을 케이스의 [fluid]에 그대로 적는다. 점성은 온도에 따라 크게 바뀐다.")
end

function fluid_record(entry::Fluid)
    keys = record("name" => entry.name, "density" => entry.density_kg_m3, "viscosity" => entry.viscosity_m2_s)
    heat_keys = record("name" => entry.name, "density" => entry.density_kg_m3, "viscosity" => entry.viscosity_m2_s,
                       "conductivity" => entry.conductivity_w_mk, "specific_heat" => entry.specific_heat_j_kgk)
    return record("name" => entry.name, "description" => entry.text, "case" => keys, "heat_case" => heat_keys, "limits" => entry.limits, "source" => entry.source)
end
