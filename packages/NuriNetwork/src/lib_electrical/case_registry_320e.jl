# 작업 320e 냉각판 (Edge Cooling, Parallel Channels, U-shaped Channels)을 케이스 파일 (CLI) 부품 type으로 등록한다.
# nodes는 [fluid_in, fluid_out, 면 1 셀 마디…, (면 2 셀 마디…)] 순서다.

const COOLING_PLATE_CASE_KEYS = (; NumElementsX=:nx, NumElementsY=:ny, PlateThickness=:thickness_m,
    PlateThermalConductivity=:conductivity_W_mK, PlateDensity=:density_kg_m3, PlateSpecificHeat=:specific_heat_J_kgK,
    InitialTemperature=:initial_temperature_K, DoubleSided=:double_sided, Side1Locations=:side1_centers_m,
    Side1Dimensions=:side1_sizes_m, Side2Locations=:side2_centers_m, Side2Dimensions=:side2_sizes_m,
    Direction=:direction, roughness=:roughness_m, InitialPressure=:initial_pressure_Pa, sensors=:sensors,
    sheet_temperatures=:sheet_temperatures)

battery_edge_cooling(; keywords...) = BatteryCoolingPlate(; kind=:edge, keywords...)
battery_parallel_channels(; keywords...) = BatteryCoolingPlate(; kind=:parallel, keywords...)
battery_flat_channels(; keywords...) = BatteryCoolingPlate(; kind=:flat, keywords...)

register_network_component!("battery_edge_cooling", battery_edge_cooling,
    merge(COOLING_PLATE_CASE_KEYS, (; ChannelArea=:channel_area_m2, ChannelDiameter=:channel_diameter_m));
    symbol_keywords=(:direction, :sheet_temperatures))
register_network_component!("battery_parallel_channels", battery_parallel_channels,
    merge(COOLING_PLATE_CASE_KEYS, (; NumChannels=:channel_count, ChannelDiameter=:channel_diameter_m,
        DistributorDiameter=:distributor_diameter_m)); symbol_keywords=(:direction, :sheet_temperatures))
register_network_component!("battery_flat_channels", battery_flat_channels,
    merge(COOLING_PLATE_CASE_KEYS, (; ChannelThickness=:channel_thickness_m, NumPasses=:pass_count,
        BarrierWidth=:barrier_width_m)); symbol_keywords=(:direction, :sheet_temperatures))
