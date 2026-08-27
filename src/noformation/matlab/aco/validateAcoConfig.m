function validateAcoConfig(cfg)
%VALIDATEACOCONFIG Fail early on inconsistent staged-search parameters.
required = {'map_id','map_origin_m','meters_per_cell','flight_altitude_m', ...
    'uav_count','spawn_spacing_m', ...
    'ant_count','iterations','stage_iterations','path_steps', ...
    'min_lookahead','max_lookahead','dispatcher_host','dispatcher_port'};
for i = 1:numel(required)
    if ~isfield(cfg, required{i})
        error('ACO:MissingConfig', 'Missing config field: %s', required{i});
    end
end
if numel(cfg.map_origin_m) ~= 2
    error('ACO:InvalidConfig', 'map_origin_m must contain [x,y].');
end
if numel(cfg.stage_iterations) ~= numel(cfg.path_steps) ...
        || isempty(cfg.stage_iterations)
    error('ACO:InvalidConfig', ...
        'stage_iterations and path_steps must be non-empty and equally sized.');
end
if any(diff(cfg.stage_iterations) <= 0) ...
        || cfg.stage_iterations(end) < cfg.iterations
    error('ACO:InvalidConfig', ...
        'stage_iterations must increase and cover all iterations.');
end
if cfg.min_lookahead < 1 || cfg.max_lookahead < cfg.min_lookahead
    error('ACO:InvalidConfig', 'Invalid lookahead range.');
end
if cfg.ant_count < 1 || cfg.iterations < 1 ...
        || cfg.meters_per_cell <= 0 || cfg.flight_altitude_m <= 0 ...
        || cfg.spawn_spacing_m <= 0
    error('ACO:InvalidConfig', 'Counts, scale and altitude must be positive.');
end
if cfg.uav_count < 1 || cfg.uav_count > 8 || cfg.uav_count ~= floor(cfg.uav_count)
    error('ACO:InvalidConfig', 'uav_count must be an integer within 1..8.');
end
end
