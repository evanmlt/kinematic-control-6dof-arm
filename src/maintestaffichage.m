% Modèle DH
robot.a = [0,-pi/2,0,-pi/2,pi/2,-pi/2];
robot.d = [0,0,265.69,30,0,0];
robot.r= [159,0,0,258,0,0];

theta1=0;
theta2=0;
theta3=-pi/4;
theta4=0;
theta5=0;
theta6= 0;
theta = [theta1, theta2 - 1.4576453, theta3 - 0.898549163, theta4, theta5, theta6]; % theta où il est droit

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

T = T*T_trans*T_rot;

afficher_robot(theta,robot);