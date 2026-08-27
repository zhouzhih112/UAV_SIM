function cfg = aco_default_config()
%ACO_DEFAULT_CONFIG  ACO 与 ROS 接口参数集中配置。
%
% 地图 4 使用本机 village_recon.sdf，并将任务区域定义为 5km x 5km。
% ACO 仍在 40x40 栅格上运行，接口层按 125m/格转换为真实 ENU 坐标，
% 因此不改变原 ACO 搜索与信息素更新逻辑。

cfg.map_id = 4;
cfg.map_name = 'village_recon_5km';
cfg.map_origin_m = [-625.0, -625.0];
cfg.meters_per_cell = 125.0;
cfg.flight_altitude_m = 30.0;
cfg.frame_id = 'map';
cfg.uav_count = 8;
% Gazebo 物理出生编队保持紧凑；不要与 125m 搜索栅格混为一体。
cfg.spawn_spacing_m = 10.0;

% 原配置为 15 只蚂蚁、30 轮、最长 200 步，在 50km x 50km 地图上很慢。
% 下面参数适合 8 机 SITL 联调；需要更优解时再逐步增加 ant_count/iterations。
cfg.ant_count = 6;
cfg.iterations = 12;
cfg.stage_iterations = [3, 6, 9, 12];
cfg.path_steps = [6, 8, 10, 12];
% 可执行任务必须从各 UAV 的真实出生点起步，因此默认关闭早期随机起点。
% 如只做算法对比、不下发实机，可改回 3。
cfg.random_start_stages = 1;
cfg.min_lookahead = 1;
cfg.max_lookahead = 3;
cfg.lookahead_gain = 1.5;
cfg.goal_cluster_size = 6;
cfg.guide_point_threshold = 2;
cfg.random_seed = 42;
cfg.show_plots = true;

% TCP dispatcher。可用环境变量覆盖主机，便于 MATLAB 与 ROS 分机部署。
cfg.publish_tcp = true;
cfg.dispatcher_host = getenv('ACO_DISPATCHER_HOST');
if isempty(cfg.dispatcher_host)
    cfg.dispatcher_host = '127.0.0.1';
end
cfg.dispatcher_port = 15000;
cfg.tcp_timeout_s = 10;

cfg.export_excel = true;
cfg.export_json = true;
cfg.output_dir = fullfile(fileparts(mfilename('fullpath')), 'output');
end
