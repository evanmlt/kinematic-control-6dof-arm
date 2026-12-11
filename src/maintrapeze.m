% Modèle DH
robot.a = [0,-pi/2,0,-pi/2,pi/2,-pi/2];
robot.d = [0,0,265.69,30,0,0];
robot.r= [159,0,0,258,0,0];

theta1=0;
theta2=0;
theta3=0;
theta4=0;
theta5=0;
theta6= 0;
theta = [theta1, theta2 - 1.4576453, theta3 - 0.898549163, theta4, theta5, theta6];

T = MGD(theta,robot);

% Translation de 123 + 112 mm
T_trans = [1, 0, 0, 0;
           0, 1, 0, 0;
           0, 0, 1, 123+112;
           0, 0, 0, 1];

% Rotation de pi autour de Z6
T_rot = [cos(pi), -sin(pi), 0, 0;
         sin(pi), cos(pi), 0, 0;
         0, 0, 1, 0;
         0, 0, 0, 1];

T = T*T_trans*T_rot

afficher_robot(theta,robot);


%loi trapeze
qi = [0, 0, 0, 0, 0, 0];
qf = [0, -pi/4, pi/2, 0, 0, 0];
duree = 1;   %s

robot.vmax = [3.3, 3.3, 3.3, 3.3, 3.2, 3.2];  % rad/s
robot.amax = [30, 30, 30, 30, 30, 30]; % rad/s²

Param = CalculeTrapeze(robot, qi, qf, duree);

% discretisation
N = 400;
dt = duree / (N-1);

q = zeros(6,N);
v = zeros(6,N);
a = zeros(6,N);
time = zeros(1,N);

for i=1:N
    t = (i-1)*dt;
    time(i) = t;

    q(:,i) = CalculeQ(robot, Param, t);

    if i>1
        v(:,i) = ( q(:,i) - q(:,i-1) ) / dt;
    end

    if i>2
        a(:,i) = ( v(:,i) - v(:,i-1) ) / dt;
    end
end

% AFFICHAGE

figure;
plot(time, q);
xlabel('Temps (s)');
ylabel('Position articulaire (rad)');
title('q(t) Loi trapèze');
legend('q1','q2','q3','q4','q5','q6');

figure;
plot(time, v);
xlabel('Temps (s)');
ylabel('Vitesse (rad/s)');
title('v(t) dérivée numérique');
legend('v1','v2','v3','v4','v5','v6');

figure;
plot(time, a);
xlabel('Temps (s)');
ylabel('Accélération (rad/s²)');
title('a(t) dérivée numérique');
legend('a1','a2','a3','a4','a5','a6');