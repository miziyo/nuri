function sy_ports(model_value)
% Synchronizer와 Double-Sided Synchronizer의 포트 수, 포트 종류, 보이는 매개변수를 쓴다.
load_system('sdl_lib');
blocks = {'sdl_lib/Clutches/Synchronizer', 'sdl_lib/Clutches/Double-Sided Synchronizer'};
for k = 1:numel(blocks)
    model = 'sy_port_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    if nargin >= 1
        add_block(blocks{k}, [model '/B'], 'model', model_value);
    else
        add_block(blocks{k}, [model '/B']);
    end
    ph = get_param([model '/B'], 'PortHandles');
    fprintf('== %s: LConn %d RConn %d\n', blocks{k}, numel(ph.LConn), numel(ph.RConn));
    pc = get_param([model '/B'], 'PortConnectivity');
    for p = 1:numel(pc)
        fprintf('  port %s at [%g %g]\n', pc(p).Type, pc(p).Position(1), pc(p).Position(2));
    end
    names = get_param([model '/B'], 'MaskNames');
    visible = get_param([model '/B'], 'MaskVisibilities');
    values = get_param([model '/B'], 'MaskValues');
    for n = 1:numel(names)
        if strcmp(visible{n}, 'on') && ~endsWith(names{n}, '_unit') && ~endsWith(names{n}, '_conf')
            unit = '';
            index = find(strcmp(names, [names{n} '_unit']), 1);
            if ~isempty(index), unit = values{index}; end
            fprintf('  %s = %s %s\n', names{n}, values{n}, unit);
        end
    end
    close_system(model, 0);
end
end
