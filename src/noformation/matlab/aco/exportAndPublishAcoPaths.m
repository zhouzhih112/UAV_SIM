function result = exportAndPublishAcoPaths(best_Path, cfg)
%EXPORTANDPUBLISHACOPATHS 将 ACO 栅格路径转换为 ROS ENU 米制路径。
%
% TCP 协议为单行 UTF-8 JSON：
% {"paths":[{"uav_id":0,"frame_id":"map","waypoints":[[x,y,z], ...]}]}

if isempty(best_Path)
    error('ACO:EmptyResult', 'ACO did not produce any UAV path.');
end
if ~exist(cfg.output_dir, 'dir')
    mkdir(cfg.output_dir);
end

n_uav = numel(best_Path);
paths = repmat(struct('uav_id', 0, 'frame_id', cfg.frame_id, ...
    'waypoints', []), 1, n_uav);

all_uav_id = [];
all_sequence = [];
all_x = [];
all_y = [];
all_z = [];

for i = 1:n_uav
    grid_path = best_Path{i};
    if isempty(grid_path)
        error('ACO:EmptyUavPath', 'UAV %d has an empty path.', i - 1);
    end

    % 只消除连续重复点，保留搜索路径中的回访行为和次序。
    keep = [true; any(diff(grid_path(:,1:2), 1, 1) ~= 0, 2)];
    grid_xy = grid_path(keep, 1:2);
    world_xy = (grid_xy - 1) * cfg.meters_per_cell + cfg.map_origin_m;
    waypoints = [world_xy, ...
        repmat(cfg.flight_altitude_m, size(world_xy,1), 1)];

    % 第一目标点必须位于该机真实出生点正上方。后续搜索点仍按
    % 5km/40格映射，物理出生间距与搜索栅格分辨率彼此独立。
    spawn_offsets = [0,0; 0,1; 0,-1; -1,1; -1,0; -1,-1; -2,0; -2,1];
    waypoints(1,1:2) = spawn_offsets(i,:) * cfg.spawn_spacing_m;

    paths(i).uav_id = i - 1;  % MATLAB 1-based -> ROS UAV0-based
    paths(i).frame_id = cfg.frame_id;
    paths(i).waypoints = waypoints;

    count = size(waypoints, 1);
    all_uav_id = [all_uav_id; repmat(i - 1, count, 1)]; %#ok<AGROW>
    all_sequence = [all_sequence; (0:count-1)']; %#ok<AGROW>
    all_x = [all_x; waypoints(:,1)]; %#ok<AGROW>
    all_y = [all_y; waypoints(:,2)]; %#ok<AGROW>
    all_z = [all_z; waypoints(:,3)]; %#ok<AGROW>
end

payload = struct('map_name', cfg.map_name, ...
    'area_size_m', 40 * cfg.meters_per_cell, ...
    'meters_per_cell', cfg.meters_per_cell, ...
    'map_origin_m', cfg.map_origin_m, ...
    'uav_count', cfg.uav_count, ...
    'spawn_spacing_m', cfg.spawn_spacing_m, ...
    'paths', paths);
json_text = jsonencode(payload);
json_file = fullfile(cfg.output_dir, 'aco_paths.json');
excel_file = fullfile(cfg.output_dir, 'aco_paths.xlsx');

if cfg.export_json
    file_id = fopen(json_file, 'w', 'n', 'UTF-8');
    if file_id < 0
        error('ACO:ExportFailed', 'Cannot open %s for writing.', json_file);
    end
    file_cleanup = onCleanup(@() fclose(file_id)); %#ok<NASGU>
    fwrite(file_id, json_text, 'char');
end

if cfg.export_excel
    route_table = table(all_uav_id, all_sequence, all_x, all_y, all_z, ...
        'VariableNames', {'uav_id','sequence','x_m','y_m','z_m'});
    writetable(route_table, excel_file, 'Sheet', 'waypoints');
end

published = false;
ack = '';
if cfg.publish_tcp
    try
        client = tcpclient(cfg.dispatcher_host, cfg.dispatcher_port, ...
            'Timeout', cfg.tcp_timeout_s);
        wire_data = [unicode2native(json_text, 'UTF-8'), uint8(10)];
        write(client, wire_data, 'uint8');
        ack = char(readline(client));
        ack_data = jsondecode(ack);
        published = isfield(ack_data, 'ok') && ack_data.ok;
        if ~published
            warning('ACO:DispatcherRejected', 'Dispatcher rejected paths: %s', ack);
        end
    catch exception
        warning('ACO:TcpPublishFailed', ...
            'Paths were exported but TCP publish failed: %s', exception.message);
    end
end

result = struct('paths', paths, 'json_file', json_file, ...
    'excel_file', excel_file, 'published', published, 'ack', ack);
if cfg.export_json
    fprintf('ACO路径已导出: %s\n', json_file);
end
if cfg.export_excel
    fprintf('Excel路径已导出: %s\n', excel_file);
end
if published
    fprintf('已通过 TCP 发布 %d 架 UAV 的任务路径。\n', n_uav);
end
end
