%% Pure Pursuit Example SIN Visualizer2D

clear all
close all
clc

%% Parámetros del robot
R = 0.1;
L = 0.5;

dd = differentialDriveKinematics( ...
    "TrackWidth", L, ...
    "VehicleInputs", "VehicleSpeedHeadingRate");

%% Parámetros de simulación
sampleTime = 0.1;
tVec = 0:sampleTime:75;

%% Pose inicial
initPose = [4;4;0];

pose = zeros(3,numel(tVec));
pose(:,1) = initPose;

%% Waypoints
waypoints = [
   -10   8;   % B
     4   4;   % A
     8  -1;   % C
    -7  -6;   % D
     0   5;   % E
    -3   0;   % F
     2  -5;   % G
     0   0    % H
];

%% Controlador Pure Pursuit
controller = controllerPurePursuit;

controller.Waypoints = waypoints;
controller.LookaheadDistance = 0.15;
controller.DesiredLinearVelocity = 0.5;
controller.MaxAngularVelocity = 3;

%% Figura
figure

%% Simulación
for idx = 2:numel(tVec)

    % Controlador
    [v,w] = controller(pose(:,idx-1));

    % Conversión manual body -> world
    theta = pose(3,idx-1);

    vel = [ v*cos(theta);
            v*sin(theta);
            w ];

    % Integración
    pose(:,idx) = pose(:,idx-1) + vel*sampleTime;

    %% Dibujar
    clf

    % Waypoints
    plot(waypoints(:,1),waypoints(:,2),'ro--','LineWidth',2)
    hold on

    % Trayectoria
    plot(pose(1,1:idx),pose(2,1:idx),'b','LineWidth',2)

    % Robot actual
    plot(pose(1,idx),pose(2,idx),'ko','MarkerSize',10,'MarkerFaceColor','k')

    grid on
    axis equal

    xlim([-10 10])
    ylim([-10 10])

    title('Seguimiento de Waypoints - Pure Pursuit')

    drawnow

end