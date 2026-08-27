%% Four-VTOL smooth ROS/PX4 reference workbook generator
% This is the single MATLAB source for:
%   data/UAV_dataset_4uav_ros_vtol_combined.xlsx
%
% The first eight seconds form a C2-continuous handoff from the physical
% fixed-wing transition to the original periodic reference.  Position is
% integrated from the smoothed velocity, while angular rates are obtained
% from first differences of the smoothed attitude variables.  The angle of
% attack is calibrated from PX4 ULog steady-flight data for standard_vtol;
% this avoids commanding the old 4.3 deg nose-up bias during level flight.
% Fault and DoS columns remain event labels for online ROS injection; they
% do not disturb this nominal reference trajectory.

clear; clc;

%% Configuration
dt = 0.005;
duration = 90.0;
time = (0:dt:duration)';
sample_count = numel(time);
uav_count = 4;
blend_duration = 8.0;
% The four-aircraft physical handoff measured 17.38--17.50 m/s.  Matching
% the first Excel speed prevents an immediate along-track distance error.
handoff_speed = 17.4;
% ULog calibration (two 90 s, four-aircraft physical runs): the controller's
% safe lower bound produced the smallest height bias for this standard_vtol
% model, so no artificial alpha oscillation is added to the height command.
handoff_alpha = 0.010;
trim_alpha = 0.010;
alpha_excitation = 0.000;
gravity = 9.80665;

package_dir = fileparts(mfilename('fullpath'));
output_file = fullfile(package_dir, 'data', ...
    'UAV_dataset_4uav_ros_vtol_combined.xlsx');

%% Fifth-order C2 connector: w(0)=0, w(T)=1, w'/w'' vanish at both ends
s = min(max(time / blend_duration, 0), 1);
blend = 10*s.^3 - 15*s.^4 + 6*s.^5;

speed_omega = 2*pi/30;
heading_omega = 2*pi/60;
altitude_omega = 2*pi/45;

periodic_speed = 20.0 + 1.2*sin(speed_omega*time);
periodic_heading = 0.16*sin(heading_omega*time);
periodic_altitude = 50.0 + 1.5*sin(altitude_omega*time);

speed = handoff_speed + blend.*(periodic_speed - handoff_speed);
heading = blend.*periodic_heading;
altitude = 50.0 + blend.*(periodic_altitude - 50.0);

altitude_rate = gradient(altitude, dt);
horizontal_speed = sqrt(max(speed.^2 - altitude_rate.^2, 0));
flight_path = atan2(altitude_rate, max(horizontal_speed, 1e-9));
heading_rate = gradient(heading, dt);
bank = atan2(speed.*heading_rate, gravity);

initial_xy = [
     0, -40;
   -12,   0;
   -24,  40;
   -36,  80
];

fault_windows = [30,34; 45,49; 60,64; 75,79];
% DoS_Flag is a receiver-level label: it is one whenever any directed
% communication link entering that UAV is attacked.  These windows mirror
% config/paper_scenarios.yaml and the original five-node MATLAB schedule.
dos_receiver_windows = {
    [10,17; 40,48];          % UAV1: a41, a31
    [15,22; 50,57];          % UAV2: a02 (Leader), a42
    [20,28; 65,71; 80,86];   % UAV3: a13, a03 (Leader), a23
    [35,42; 75,82]           % UAV4: a24, a14
};

column_names = {
    'Time', 'x', 'y', 'h', 'V', 'chi', 'gamma', 'mu', 'alpha', ...
    'beta', 'p', 'q', 'r', 'T', 'psi2', 'psi3', ...
    'Fault_Flag', 'DoS_Flag'
};

uav_tables = cell(1, uav_count);
for uav = 1:uav_count
    phase = (uav - 1)*0.7;
    periodic_alpha = trim_alpha + ...
        alpha_excitation*sin(2*pi*time/18 + phase);
    periodic_beta = 0.004*sin(2*pi*time/22 + phase);
    alpha = handoff_alpha + blend.*(periodic_alpha - handoff_alpha);
    beta = blend.*periodic_beta;

    % The reference path is dynamically consistent with V/chi/gamma.
    velocity_x = horizontal_speed.*cos(heading);
    velocity_y = horizontal_speed.*sin(heading);
    x = initial_xy(uav,1) + cumtrapz(time, velocity_x);
    y = initial_xy(uav,2) + cumtrapz(time, velocity_y);

    % First differences of smoothed attitude variables.  q uses the
    % flight-path plus angle-of-attack pitch approximation; r is the
    % course-rate component about the vertical/body axis.
    p = gradient(bank, dt);
    q = gradient(flight_path + alpha, dt);
    r = heading_rate.*cos(flight_path);

    thrust = 28.0 + 2.5*sin(speed_omega*time) + 0.4*(uav - 1);
    psi2 = alpha.*sin(bank);
    psi3 = alpha.*cos(bank);
    fault_flag = double(time >= fault_windows(uav,1) & ...
        time < fault_windows(uav,2));
    dos_flag = zeros(sample_count, 1);
    receiver_windows = dos_receiver_windows{uav};
    for event = 1:size(receiver_windows, 1)
        dos_flag = max(dos_flag, double( ...
            time >= receiver_windows(event,1) & ...
            time < receiver_windows(event,2)));
    end

    values = [
        time, x, y, altitude, speed, heading, flight_path, bank, ...
        alpha, beta, p, q, r, thrust, psi2, psi3, fault_flag, dos_flag
    ];
    assert(size(values,2) == 18, 'UAV%d must have 18 columns.', uav);
    assert(all(isfinite(values), 'all'), 'UAV%d contains NaN/Inf.', uav);
    assert(all(speed >= 14 & speed <= 28), ...
        'UAV%d speed is outside the fixed-wing envelope.', uav);
    assert(all(altitude >= 42 & altitude <= 58), ...
        'UAV%d altitude is outside the safety envelope.', uav);
    assert(all(abs(alpha - 0.010) <= 1e-12), ...
        'UAV%d alpha is outside the calibrated standard_vtol envelope.', uav);
    uav_tables{uav} = array2table(values, 'VariableNames', column_names);
end

%% Preserve the existing online event-link sheet convention
link_names = {'a12','a13','a14','a21','a23','a24', ...
              'a31','a32','a34','a41','a42','a43'};
link_values = ones(sample_count, numel(link_names));
% Physical UAV-to-UAV attacks.  Virtual Leader links a02/a03 are not part
% of this 4x4 sheet and are represented by the receiver DoS_Flag plus the
% independent Leader-link gate in the ROS paper scenario.
physical_dos_events = {
    'a41', 10, 17;
    'a13', 20, 28;
    'a24', 35, 42;
    'a31', 40, 48;
    'a42', 50, 57;
    'a14', 75, 82;
    'a23', 80, 86
};
for event = 1:size(physical_dos_events, 1)
    link_name = physical_dos_events{event,1};
    start_time = physical_dos_events{event,2};
    end_time = physical_dos_events{event,3};
    link_values(time >= start_time & time < end_time, ...
        strcmp(link_names, link_name)) = 0;
end
link_table = array2table([time, link_values], ...
    'VariableNames', [{'Time'}, link_names]);

%% Validate formation separation and export
minimum_separation = inf;
for first = 1:uav_count
    for second = first+1:uav_count
        dx = uav_tables{first}.x - uav_tables{second}.x;
        dy = uav_tables{first}.y - uav_tables{second}.y;
        minimum_separation = min(minimum_separation, min(hypot(dx,dy)));
    end
end
assert(minimum_separation >= 20, ...
    'Minimum separation %.3f m is below 20 m.', minimum_separation);

if exist(output_file, 'file')
    delete(output_file);
end
for uav = 1:uav_count
    writetable(uav_tables{uav}, output_file, ...
        'Sheet', sprintf('UAV%d', uav));
end
writetable(link_table, output_file, 'Sheet', 'Communication_Links');

fprintf('Generated smooth PX4 handoff workbook:\n  %s\n', output_file);
fprintf('Samples per UAV: %d, handoff: %.1f m/s -> periodic reference in %.1f s\n', ...
    sample_count, handoff_speed, blend_duration);
fprintf('ULog-calibrated alpha: %.3f rad handoff -> %.3f +/- %.3f rad trim\n', ...
    handoff_alpha, trim_alpha, alpha_excitation);
fprintf('Minimum horizontal separation: %.3f m\n', minimum_separation);
