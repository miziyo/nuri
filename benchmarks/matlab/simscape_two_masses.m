function model = simscape_two_masses()
% Modelica 표준 라이브러리 Modelica.Thermal.HeatTransfer.Examples.TwoMasses를 Simscape로 옮긴다 (작업 013).
% mass1: C = 15 J/K, T(0) = 373.15 K. mass2: C = 15 J/K, T(0) = 273.15 K. 열전도체 G = 10 W/K (R = 0.1 K/W).
% 실험 설정: StopTime = 1.0 s. 정확한 해: T1 = 323.15 + 50 exp(-4 t / 3), T2 = 323.15 - 50 exp(-4 t / 3).
model = 'two_masses';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', [model '/mass1'], 'mass', '15', 'sp_heat', '1', ...
    'T_specify', 'on', 'T_priority', 'High', 'T', '373.15');
add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', [model '/mass2'], 'mass', '15', 'sp_heat', '1', ...
    'T_specify', 'on', 'T_priority', 'High', 'T', '273.15');
add_block('fl_lib/Thermal/Thermal Elements/Thermal Resistance', [model '/conduction'], 'resistance', '0.1');
m1 = get_param([model '/mass1'], 'PortHandles');
m2 = get_param([model '/mass2'], 'PortHandles');
c = get_param([model '/conduction'], 'PortHandles');
s = get_param([model '/Solver'], 'PortHandles');
add_line(model, c.LConn(1), m1.LConn(1));
add_line(model, c.RConn(1), m2.LConn(1));
add_line(model, s.RConn(1), m1.LConn(1));
end
