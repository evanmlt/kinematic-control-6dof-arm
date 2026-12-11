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
qf = [0, pi/4, -pi/2, 0, 0, 0];
%plage de valeurs : −π → π ;  −π/2 → π/2; −π/2→ 3π/4; −π → π; −π/2 → π/2; −π → π
duree =1;   %s

robot.vmax = [3.3, 3.3, 3.3, 3.3, 3.2, 3.2];  % rad/s

Param = CalculePolyParam(robot, qi, qf, duree);

x_pos = zeros(1, N);
y_pos = zeros(1, N);
z_pos = zeros(1, N);
v_xy = zeros(1, N);
time = zeros(1, N);

for i=1:N
    
    %LOI POLYNOMIALE
    t = (i-1) * dt;
    q = CalculeQPolynomiale(robot, Param, t);
    qd = CalculeQdPoly(robot, Param, t);
    qdd = CalculeQddPoly(robot, Param, t);
    
    q_joint(:, i) = q;
    qd_joint(:, i) = qd;
    qdd_joint(:, i) = qdd;

    % Vérification des vitesses max
    if any(abs(qd) > robot.vmax)
        fprintf('Vitesse max dépassée à t = %f s\n', t);
    end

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


end


pause(2)
%Arrete le simulateur
vrep.simxStopSimulation(clientID,vrep.simx_opmode_oneshot_wait);
% Ferme la connexion réseau à VREP
vrep.simxFinish(-1);

vrep.delete();


figure; %positions articulaires
hold on;
for j = 1:6
    plot(time, q_joint(j, :));
end
xlabel('Temps (s)');
ylabel('Position articulaire (rad)');
title('Évolution des positions articulaires');
legend('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6');
grid on;

figure; %vitesses articulaires
hold on;
for j = 1:6
    plot(time, qd_joint(j, :));
end
xlabel('Temps (s)');
ylabel('Vitesse articulaire (rad/s)');
title('Évolution des vitesses articulaires');
legend('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6');
grid on;


figure; %accelérations articulaires
hold on;
for j = 1:6
    plot(time, qdd_joint(j, :));
end
xlabel('Temps (s)');
ylabel('Accélération articulaire (rad/s²)');
title('Évolution des accélérations articulaires');
legend('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6');
grid on;

