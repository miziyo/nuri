function model = simscape_heat_grid(n)
% n x n 균일 2D 열 격자를 Simscape Thermal 블록으로 만든다 (작업 013).
% 절점마다 Thermal Mass (C = 1 J/K: 질량 1 kg, 비열 1 J/(kg K)).
% 이웃 절점 사이와 바깥 경계에서 300 K 고정 절점 사이에 Thermal Resistance R = h^2 K/W, h = 1/(n+1).
% 초기 온도 300 + 100 sin(pi x) sin(pi y). 정확한 해는 300 + 100 sin sin exp(-lambda t),
% lambda = (8/h^2) sin^2(pi h/2) (Nuri의 benchmarks와 같은 식).
model = sprintf('heat_grid_%d', n);
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
h = 1 / (n + 1);
resistance = h^2;
mass_lib = 'fl_lib/Thermal/Thermal Elements/Thermal Mass';
resistance_lib = 'fl_lib/Thermal/Thermal Elements/Thermal Resistance';

add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Thermal/Thermal Sources/Temperature Source', [model '/Ambient'], 'temperature', '300');
ambient = get_param([model '/Ambient'], 'PortHandles');
solver = get_param([model '/Solver'], 'PortHandles');
% Temperature Source는 포트 하나의 절점 온도를 300 K로 고정한다 (기준은 절대 영도).
ambient_port = ambient.LConn(1);
add_line(model, solver.RConn(1), ambient_port);

mass_port = zeros(n, n);
for j = 1:n
    for i = 1:n
        name = sprintf('%s/M_%d_%d', model, i, j);
        initial_K = 300 + 100 * sin(pi * i * h) * sin(pi * j * h);
        add_block(mass_lib, name, 'mass', '1', 'sp_heat', '1', ...
            'T_specify', 'on', 'T_priority', 'High', 'T', sprintf('%.17g', initial_K), ...
            'Position', [60 * i, 60 * j, 60 * i + 30, 60 * j + 30]);
        ports = get_param(name, 'PortHandles');
        mass_port(i, j) = ports.LConn(1);
    end
end
count = 0;
    function connect_resistor(port_a, port_b)
        count = count + 1;
        name = sprintf('%s/R_%d', model, count);
        add_block(resistance_lib, name, 'resistance', sprintf('%.17g', resistance));
        ports = get_param(name, 'PortHandles');
        add_line(model, ports.LConn(1), port_a);
        add_line(model, ports.RConn(1), port_b);
    end
for j = 1:n
    for i = 1:n
        if i < n
            connect_resistor(mass_port(i, j), mass_port(i + 1, j));
        end
        if j < n
            connect_resistor(mass_port(i, j), mass_port(i, j + 1));
        end
        if i == 1
            connect_resistor(mass_port(i, j), ambient_port);
        end
        if i == n
            connect_resistor(mass_port(i, j), ambient_port);
        end
        if j == 1
            connect_resistor(mass_port(i, j), ambient_port);
        end
        if j == n
            connect_resistor(mass_port(i, j), ambient_port);
        end
    end
end
end
