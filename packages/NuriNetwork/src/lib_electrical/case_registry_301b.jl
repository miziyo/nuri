# 작업 301b SPICE 다항식 제어 원천을 케이스 파일 (CLI) 부품 type으로 등록한다. 키 P는 다항식 계수 목록이다.

register_network_component!("pvcvs", PVCVS, (P=:coefficients,))
register_network_component!("pvcvs2", PVCVS2, (P=:coefficients,))
register_network_component!("pvccs", PVCCS, (P=:coefficients,))
register_network_component!("pvccs2", PVCCS2, (P=:coefficients,))
register_network_component!("pccvs", PCCVS, (P=:coefficients,))
register_network_component!("pccvs2", PCCVS2, (P=:coefficients,))
register_network_component!("pcccs", PCCCS, (P=:coefficients,))
register_network_component!("pcccs2", PCCCS2, (P=:coefficients,))
