% 051c 시험: Limited-Slip Differential의 안쪽 클러치가 temperature_TLU를 받는지 확인한다.
% D를 땅에 묶고 S1을 속도 원천 ω = 10 rad/s로 돌린다 (S2 = −S1, 미끄럼 20 rad/s). H는 단열, 열 질량 1e9 J/K로 T ≈ 300 K.
% 결과 (R2026a): temperature_TLU = [400 500 600]과 [280 300 320]에서 S1 토크가 같다 (−61.46084754 N·m).
% 클러치 축은 기본값 [280 300 320]에 고정된다: μ = 행 2의 20 rad/s 값 0.196, τ_c = 300·4·0.13·0.196 = 30.58,
% S1 토크 = τ_c (1 + 1/0.99).
% 포트 (thermal): LConn = (D, H), RConn = (S1, S2).
model = 'tmp_lsd';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model); load_system('sdl_lib'); load_system('fl_lib'); load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
add_block('sdl_lib/Gears/Limited-Slip Differential', [model '/G'], 'friction_model', 'sdl.enum.gear_friction.thermal', ...
    'temperature_TLU', '[400, 500, 600]', 'efficiency_ss_TLU', '[0.99, 0.99, 0.99]', 'efficiency_cd_TLU', '[0.99, 0.99, 0.99]', ...
    'thermal_mass', '1e9', 'T_init', '300', 'mu_w_vector', '[0, 100, 1000]', ...
    'mu_coulomb_matrix', '[0.34, 0.32, 0.3; 0.2, 0.18, 0.16; 0.1, 0.09, 0.08]', 'mu_static_vector', '[0.4, 0.38, 0.36]');
add_block('fl_lib/Thermal/Thermal Elements/Perfect Insulator', [model '/Ins']);
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source', [model '/Src']);
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', [model '/Sen']);
add_block('fl_lib/Physical Signals/Sources/PS Constant', [model '/W'], 'constant', '10');
add_block('nesl_utility/PS-Simulink Converter', [model '/PSS']);
add_block('simulink/Sinks/To Workspace', [model '/Y'], 'VariableName', 'TQ', 'SaveFormat', 'Timeseries');
P = @(n) get_param([model '/' n], 'PortHandles');
L = @(a, b) add_line(model, a, b, 'autorouting', 'on');
g = P('G');
L(P('Solver').RConn(1), P('Ref').LConn(1)); L(g.LConn(1), P('Ref').LConn(1)); L(g.LConn(2), P('Ins').LConn(1));
L(P('W').RConn(1), P('Src').RConn(1)); L(P('Src').RConn(2), P('Ref').LConn(1)); L(P('Src').LConn(1), P('Sen').RConn(1));
L(P('Sen').LConn(1), g.RConn(1)); L(P('Sen').RConn(2), P('PSS').LConn(1)); add_line(model, 'PSS/1', 'Y/1');
set_param(model, 'StopTime', '1', 'SolverName', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12');
o = sim(model, 'ReturnWorkspaceOutputs', 'on'); tq = o.get('TQ');
fprintf('S1 torque end %.10g\n', tq.Data(end));
set_param([model '/G'], 'temperature_TLU', '[280, 300, 320]');
o = sim(model, 'ReturnWorkspaceOutputs', 'on'); tq = o.get('TQ');
fprintf('S1 torque end (axis 280..320) %.10g\n', tq.Data(end));
close_system(model, 0);
