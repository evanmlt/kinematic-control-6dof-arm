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
qf = [0, pi/8 - pi/96, 3*pi/8 + pi/96, 0, pi/4, 0];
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


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%  Commande cinematique à vitesse lin const
N_trajet = 150;
delta_y = 10;

q_actuel = zeros(6,1);
for j = 1:6
    [~, q_actuel(j)] = vrep.simxGetJointPosition(clientID, listObjects(j).handle, vrep.simx_opmode_oneshot_wait);
end

T = MGD(q_actuel, robot);

%Valeurs désirées
A_d = T(1:3, 1:3);
P_init = T(1:3,4);
P_final = T(1:3, 4);
P_final(2) = P_final(2) +delta_y;

%P_ddot = [0.05; 0.0; 0.0];  
%omega_d = [0; 0; 0];
Kp = eye(3); 
Ko = eye(3); 

for i = 1:N_trajet

    q_actuel = zeros(6,1);
    for j = 1:6
        [~, q_actuel(j)] = vrep.simxGetJointPosition(clientID, listObjects(j).handle, vrep.simx_opmode_oneshot_wait);
    end

    T_e = MGD(q_actuel, robot);
    A_e = T_e(1:3, 1:3);
    P_e = T_e(1:3, 4);

    alpha = i / N_trajet;
    P_d = (1 - alpha)*P_init + alpha*P_final; % interpolation lin    

    eps_P = P_d - P_e;
    P_edot = Kp * eps_P; %P_ddot + Kp * eps_P;

    %L = eye(3);
    R_err = A_d' * A_e;
    eps_O = 0.5 * [R_err(3,2) - R_err(2,3);
                    R_err(1,3) - R_err(3,1);
                    R_err(2,1) - R_err(1,2)];

    omega_e = -Ko * eps_O; %inv(L) * (Ko * eps_O + L' * omega_d);


    Xdot_d = [0; P_edot(2); 0; omega_e]; %[P_edot; omega_e];

    J = jacobienne(q_actuel, robot, P_e);

    %vitesse articulaire puis integration
    qdot = pinv(J)*Xdot_d;
    q_c = q_actuel + qdot*dt;

    for j = 1:6
        vrep.simxPauseCommunication(clientID, 1);
        vrep.simxSetJointTargetPosition(clientID, listObjects(j).handle, q_c(j), vrep.simx_opmode_oneshot);    
        vrep.simxPauseCommunication(clientID, 0);
    end

    % Active 1 pas de simulation :
    vrep.simxSynchronousTrigger(clientID);
end



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%retour à la position initiale avec loi polynomiale
Param_retour = CalculePolyParam(robot, q_c, qi, duree);
for i = 1:N
    t = (i - 1) * dt;
    q = CalculeQPolynomiale(robot, Param_retour, t);

        % Vérification des vitesses max
    if any(abs(qd) > robot.vmax)
        fprintf('Vitesse max dépassée à t = %f s\n', t);
    end
    
    % Envoie des angles au simulateur
    for j = 1:6
        vrep.simxPauseCommunication(clientID, 1);
        vrep.simxSetJointTargetPosition(clientID, listObjects(j).handle, q(j), vrep.simx_opmode_oneshot);
        vrep.simxPauseCommunication(clientID, 0);
    end
    
    % Active 1 pas de simulation :
    vrep.simxSynchronousTrigger(clientID);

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
