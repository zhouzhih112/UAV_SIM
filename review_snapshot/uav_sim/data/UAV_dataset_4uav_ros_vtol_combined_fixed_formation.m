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
% Match the workbook currently loaded by the GUI: fixed-wing handoff starts
% at 14 m/s and the shared periodic reference settles at 17 +/- 1 m/s.
handoff_speed = 14.0;
% ULog calibration (two 90 s, four-aircraft physical runs): the controller's
% safe lower bound produced the smallest height bias for this standard_vtol
% model, so no artificial alpha oscillation is added to the height command.
handoff_alpha = 0.010;
trim_alpha = 0.010;
alpha_excitation = 0.000;
gravity = 9.80665;

%% Output directory
% Always save the generated workbook into the ROS package data directory,
% regardless of where this MATLAB script itself is stored or launched from.
output_dir = fullfile(getenv('HOME'), 'catkin_ws', 'src', 'uav_sim', 'data');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end
output_file = fullfile(output_dir, ...
    'UAV_dataset_4uav_ros_vtol_combined.xlsx');

%% Fifth-order C2 connector: w(0)=0, w(T)=1, w'/w'' vanish at both ends
s = min(max(time / blend_duration, 0), 1);
blend = 10*s.^3 - 15*s.^4 + 6*s.^5;

speed_omega = 2*pi/30;
heading_omega = 2*pi/60;
altitude_omega = 2*pi/45;

% -------------------------------------------------------------------------
% SHARED FORMATION REFERENCE
% All four UAVs MUST use the same V/chi/gamma reference.  If one aircraft
% uses a lower speed (for example UAV4 at 14-15 m/s while the others are
% around 18 m/s), the along-track spacing will grow continuously and a
% rigid formation cannot be maintained.
% -------------------------------------------------------------------------
periodic_speed = 17.0 + 1.0*sin(speed_omega*time);
periodic_heading = 0.16*sin(heading_omega*time);
periodic_altitude = 50.0 + 1.5*sin(altitude_omega*time);

shared_speed = handoff_speed + blend.*(periodic_speed - handoff_speed);
shared_heading = blend.*periodic_heading;
shared_altitude = 50.0 + blend.*(periodic_altitude - 50.0);

shared_altitude_rate = gradient(shared_altitude, dt);
shared_horizontal_speed = sqrt(max(shared_speed.^2 - shared_altitude_rate.^2, 0));
shared_flight_path = atan2(shared_altitude_rate, max(shared_horizontal_speed, 1e-9));
shared_heading_rate = gradient(shared_heading, dt);
shared_bank = atan2(shared_speed.*shared_heading_rate, gravity);

% A single common path is integrated once.  Each UAV then receives only a
% fixed formation offset, so the relative geometry stays constant.
shared_velocity_x = shared_horizontal_speed.*cos(shared_heading);
shared_velocity_y = shared_horizontal_speed.*sin(shared_heading);
leader_x = cumtrapz(time, shared_velocity_x);
leader_y = cumtrapz(time, shared_velocity_y);

formation_xy = [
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
    [20,28; 65,71];          % UAV3: a13, a03 (Leader)
    [35,42]                  % UAV4: a24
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

    % Fixed formation geometry: every aircraft follows the SAME path
    % kinematics and differs only by a constant x/y offset.
    speed = shared_speed;
    heading = shared_heading;
    altitude = shared_altitude;
    flight_path = shared_flight_path;
    bank = shared_bank;
    heading_rate = shared_heading_rate;

    x = leader_x + formation_xy(uav,1);
    y = leader_y + formation_xy(uav,2);

    % First differences of smoothed attitude variables.  q uses the
    % flight-path plus angle-of-attack pitch approximation; r is the
    % course-rate component about the vertical/body axis.
    p = gradient(bank, dt);
    q = gradient(flight_path + alpha, dt);
    r = heading_rate.*cos(flight_path);

    % Keep the nominal reference thrust identical as well.  The online PX4
    % controller can still generate different actual thrusts as required.
    thrust = 28.0 + 2.5*sin(speed_omega*time);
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

%% Cross-UAV formation consistency checks
% These assertions deliberately fail if any future edit gives one UAV a
% different nominal speed/heading/altitude time history.
reference_speed = uav_tables{1}.V;
reference_heading = uav_tables{1}.chi;
reference_altitude = uav_tables{1}.h;
for uav = 2:uav_count
    assert(max(abs(uav_tables{uav}.V - reference_speed)) <= 1e-12, ...
        'UAV%d speed reference differs from UAV1; rigid formation will drift.', uav);
    assert(max(abs(uav_tables{uav}.chi - reference_heading)) <= 1e-12, ...
        'UAV%d heading reference differs from UAV1.', uav);
    assert(max(abs(uav_tables{uav}.h - reference_altitude)) <= 1e-12, ...
        'UAV%d altitude reference differs from UAV1.', uav);
end

fprintf('Reference speed range for ALL UAVs: %.3f to %.3f m/s\n', ...
    min(reference_speed), max(reference_speed));

%% Preserve the existing online event-link sheet convention
link_names = {'a12','a13','a14','a21','a23','a24', ...
              'a31','a32','a34','a41','a42','a43'};
% Sparse directed formation graph used by the current GUI workbook.
base_links = {'a12','a13','a24','a31','a34','a41','a42'};
link_values = zeros(sample_count, numel(link_names));
link_values(:, ismember(link_names, base_links)) = 1;
% Physical UAV-to-UAV attacks.  Virtual Leader links a02/a03 are not part
% of this 4x4 sheet and are represented by the receiver DoS_Flag plus the
% independent Leader-link gate in the ROS paper scenario.
physical_dos_events = {
    'a41', 10, 17;
    'a13', 20, 28;
    'a24', 35, 42;
    'a31', 40, 48;
    'a42', 50, 57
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
