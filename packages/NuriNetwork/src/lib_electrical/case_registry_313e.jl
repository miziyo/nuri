# 작업 313e: Environment Parameters 케이스 파일 등록 (키는 Simscape 매개변수 이름).
register_network_component!("environment_parameters", EnvironmentParameters,
    (Temperature=:temperature_K, GMIN=:minimum_conductance_S))
