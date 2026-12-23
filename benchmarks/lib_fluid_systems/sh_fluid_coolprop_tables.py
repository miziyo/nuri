# SH Hydraulic Fluid의 물 (24)과 물-글리콜 60/40 (23) 표를 CoolProp으로 만든다.
# 결과는 packages/NuriNetwork/src/lib_fluid_systems/sh_fluid_properties.jl의 표 함수에 붙여 넣는다.
# 물: IAPWS-95 (CoolProp "Water"), 압력은 max(101325 Pa, 포화 압력 + 1 kPa)인 액체.
# 물-글리콜: CoolProp 비압축 혼합물 "INCOMP::MEG-40%" (질량 기준 에틸렌 글리콜 40 %, 어는점 −23.8 °C라 −20 °C부터).
# 실행 (CoolProp 8.1.0로 만듦): pip install CoolProp && python3 sh_fluid_coolprop_tables.py
import CoolProp.CoolProp as CP


def water_row(temperature_C):
    kelvin = temperature_C + 273.15
    pressure = 101325.0
    if kelvin > 373.0:
        pressure = CP.PropsSI("P", "T", kelvin, "Q", 0, "Water") + 1000.0
    density = CP.PropsSI("D", "T", kelvin, "P", pressure, "Water")
    viscosity = CP.PropsSI("V", "T", kelvin, "P", pressure, "Water") / density
    bulk = 1.0 / CP.PropsSI("isothermal_compressibility", "T", kelvin, "P", pressure, "Water")
    return density, viscosity, bulk


def glycol_row(temperature_C):
    kelvin = temperature_C + 273.15
    fluid = "INCOMP::MEG-40%"
    density = CP.PropsSI("D", "T", kelvin, "P", 101325.0, fluid)
    viscosity = CP.PropsSI("V", "T", kelvin, "P", 101325.0, fluid) / density
    return density, viscosity


def print_table(name, temperatures, rows):
    print(name)
    for temperature, row in zip(temperatures, rows):
        print("        (" + ", ".join([f"{temperature:.2f}"] + [f"{value:.8g}" for value in row]) + "),")


water_temperatures = [0.01] + list(range(5, 251, 5))
print_table("water", water_temperatures, [water_row(t) for t in water_temperatures])
glycol_temperatures = list(range(-20, 101, 5))
print_table("glycol", glycol_temperatures, [glycol_row(t) for t in glycol_temperatures])
