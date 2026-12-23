# 작업 311c Busbar, Busbar (DC), Cable and Connectors를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

register_network_component!("busbar_three_phase", BusbarThreePhase,
    (; connections=:connections, rated_voltage_V=:rated_voltage_V, frequency_Hz=:frequency_Hz))

register_network_component!("busbar_dc", BusbarDC, (; connections=:connections, rated_voltage_V=:rated_voltage_V))

const EE_CABLE_KEYS = (:conductors, :input_connector, :output_connector, :conductivity_S_m, :relative_permeability,
    :length_m, :gauge, :diameter_m, :model_inductance, :skin_effect, :frequency_Hz, :contact_resistance_Ohm,
    :pin_conductance_S)

register_network_component!("cable_and_connectors", CableAndConnectors, NamedTuple{EE_CABLE_KEYS}(EE_CABLE_KEYS))
