clear all
clc

dt=0.01;


disp('Open Vrep Api............');
[vrep, clientID]=VrepOpenApi();

%%%%%%%%%%%%%%%%%%  POUR MODE SYNCHRO %%%%%%%%%%%%%%%%%%%%%
% configure le mode synchronous
vrep.simxSynchronous(clientID,true)

% Configure le pas de simulation à dt
% ATTENTION  pris en compte uniquement si dt=Custom sur VREP
vrep.simxSetFloatingParameter(clientID,vrep.sim_floatparam_simulation_time_step,dt,vrep.simx_opmode_oneshot)

% démarre la sumulation en mode oneshot_wait (un pas et attend)
vrep.simxStartSimulation(clientID,vrep.simx_opmode_oneshot_wait);
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%



disp('Retrieving all the joint handles.......');

%récupération des handles des articulations (joint1..joint6)
for idobj=1:6,
        objectName=strcat('joint',num2str(idobj));
        listObjects(idobj).name=objectName;
end
[all_ok, listObjects]=VrepGetHandles(vrep, clientID, listObjects);

if all_ok == false
       disp('An error occured while retrieving the object handles ==> stop simulation');
       return;
end



%-----------------
% Simulation
%-----------------

N=150;

% Modèle DH
robot.a = [0,-pi/2,0,-pi/2,pi/2,-pi/2];
robot.d = [0,0,265.69,30,0,0];
robot.r= [159,0,0,258,0,0];

qi = [0, 0, 0, 0, 0, 0];
qf = [0, -pi/4, pi/2, 0, 0, 0];
%plage de valeurs : −π → π ;  −π/2 → π/2; −π/2→ 3π/4; −π → π; −π/2 → π/2; −π → π
duree =1;   %s

robot.vmax = [3.3, 3.3, 3.3, 3.3, 3.2, 3.2];  % rad/s
robot.amax = [30, 30, 30, 30, 30, 30]; % rad/s²

Param = CalculeTrapeze(robot, qi, qf, duree);

x_pos = zeros(1, N);
y_pos = zeros(1, N);
z_pos = zeros(1, N);
v_xy = zeros(1, N);
time = zeros(1, N);

for i=1:N
    %LOI TRAPEZE
    t = (i-1) * dt;
    q = CalculeQ(robot, Param, t);

    % Envoie des angles à VREP
    for j = 1:6
        vrep.simxPauseCommunication(clientID, 1);
        vrep.simxSetJointTargetPosition(clientID, listObjects(j).handle, q(j), vrep.simx_opmode_oneshot);
        vrep.simxPauseCommunication(clientID, 0);
    end


    %Active 1 pas de simulation :
    vrep.simxSynchronousTrigger(clientID);

    %lecture des position dans vrep
    [err, q1]=vrep.simxGetJointPosition(clientID, listObjects(1).handle, vrep.simx_opmode_oneshot_wait);
    [err, q2]=vrep.simxGetJointPosition(clientID, listObjects(2).handle, vrep.simx_opmode_oneshot_wait);
    [err, q3]=vrep.simxGetJointPosition(clientID, listObjects(3).handle, vrep.simx_opmode_oneshot_wait);

    x_pos(i) = q1;
    y_pos(i) = q2;
    z_pos(i) = q3;
    time(i) = t;

% calcul de vitesse à partir de i=2
if i > 1
    dx = x_pos(i) - x_pos(i-1);
    dy = y_pos(i) - y_pos(i-1);
    dz = z_pos(i) - z_pos(i-1);
    v_xy(i) = sqrt(dx^2 + dy^2 +dz^2) / dt;
end

% calcul de l'accélération à partir de i=3
if i > 2
    a_xy(i) = (v_xy(i) - v_xy(i-1)) / dt;
end


end


pause(2)
%Arrete le simulateur
vrep.simxStopSimulation(clientID,vrep.simx_opmode_oneshot_wait);
% Ferme la connexion réseau à VREP
vrep.simxFinish(-1);

vrep.delete();


figure;
plot(time, v_xy);
xlabel('Temps (s)');
ylabel('Vitesse globale (m/s)');
title('Vitesse du robot dans le plan XY');

figure;
plot(time, a_xy);
xlabel('Temps (s)');
ylabel('Accélération globale (m/s²)');
title('Accélération du robot dans le plan XY');
