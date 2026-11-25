%% GENERAZIONE TRAIETTORIA DI RIFERIMENTO (A Spirale)
T_final = 30; % Durata simulazione in secondi
dt = 0.1;
t = (0:dt:T_final)';

r = 5;          % Raggio della spirale (m)
omega = 0.5;    % Velocità angolare di rotazione (rad/s)

% Posizioni ideali di riferimento (Integration check)
x_ref = r * cos(omega * t);
y_ref = r * sin(omega * t);
z_ref = 1 + 0.4 * t; % Il drone sale costantemente

ground_truth_trajectory = [x_ref, y_ref, z_ref];

% VELOCITÀ DESIDERATE (Derivate delle posizioni)
% vx_des = -r * omega * sin(omega * t);
% vy_des = r * omega * cos(omega * t);
% vz_des = 0.4 * ones(size(t));

% YAW DESIDERATO (Il drone si gira guardando la direzione del moto)
yaw_des = omega * t + pi/2; 

[sim_pos_des, sim_vel_des, sim_yaw_des, t_sim] = estrai_timeseries(ground_truth_trajectory);
initial_pos = sim_pos_des.Data(1,:);
pos_goal = sim_pos_des.Data(end,:);
initial_pos_ned = [initial_pos(1),initial_pos(2),-initial_pos(3)];

assignin('base', 'init_pos_ned', initial_pos_ned);
assignin('base', 'init_pos', initial_pos);
assignin('base', 'sim_pos_des', sim_pos_des);
assignin('base', 'sim_pos_des_matrix', sim_pos_des.Data);
assignin('base', 'sim_vel_des', sim_vel_des);
assignin('base', 'sim_vel_des_matrix', sim_vel_des.Data);
assignin('base', 'sim_yaw_des', sim_yaw_des);
assignin('base', 'pos_goal', pos_goal);