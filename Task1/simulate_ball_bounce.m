clear; clc; close all;

% Define variables
g = 9.81;                  % gravity, m/s^2
initial_height = 5;        % initial height, m
initial_velocity = 0;      % initial velocity, m/s
eta = 0.85;                % coefficient of restitution
num_impacts = 5;           % number of impacts with the ground

% Initial state: x = [height; velocity]
x0 = [initial_height; initial_velocity];

% Simulation time
t0 = 0;
tf = 20;

% Store data for plotting
T_all = [];
X_all = [];

% Store velocity after each impact
velocity_after_impact = zeros(num_impacts, 1);

% Current initial condition
current_t0 = t0;
current_x0 = x0;

% -----------------------------
% Loop through impacts
% -----------------------------
for i = 1:num_impacts

    % Stop integration when the ball hits the ground
    options = odeset('Events', @ground_contact);

    % Simulate continuous-time dynamics
    [t, x] = ode45(@ball_dynamics, [current_t0 tf], current_x0, options);

    
    T_all = [T_all; t];
    X_all = [X_all; x];
    x_minus = x(end, :)';
    x_plus = impact_map(x_minus, eta);
    velocity_after_impact(i) = x_plus(2);
    fprintf('Velocity immediately after impact %d: %.4f m/s\n', ...
        i, velocity_after_impact(i));
    current_t0 = t(end);
    current_x0 = x_plus;

end

% Print final answer
fprintf('\nVelocity immediately after the 5th impact: %.4f m/s\n', ...
    velocity_after_impact(5));

% -----------------------------
% Plot height
figure;
plot(T_all, X_all(:,1), 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Height y (m)');
title('Ball Bouncing: Height vs Time');
grid on;

% -----------------------------
% Plot velocity
figure;
plot(T_all, X_all(:,2), 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Velocity ydot (m/s)');
title('Ball Bouncing: Velocity vs Time');
grid on;

% -----------------------------
% Local functions
function dx = ball_dynamics(t, x)
    g = 9.81;

    y = x(1);
    ydot = x(2);

    dx = [
        ydot;
        -g
    ];

end

function [value, isterminal, direction] = ground_contact(t, x)

    y = x(1);

    value = y;          % detect when y = 0
    isterminal = 1;     % stop integration
    direction = -1;     % detect downward crossing only

end

function x_plus = impact_map(x_minus, eta)

    y_minus = x_minus(1);
    ydot_minus = x_minus(2);

    y_plus = y_minus;
    ydot_plus = -eta * ydot_minus;

    x_plus = [
        y_plus;
        ydot_plus
    ];

end
