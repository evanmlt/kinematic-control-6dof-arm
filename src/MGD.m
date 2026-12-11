function T = MGD(theta, robot)
    n = length(robot.a);
    T = eye(4);
    for i = 1:n
        a = robot.a(i);
        d = robot.d(i);
        r = robot.r(i);
        th = theta(i);

        A_i = [cos(th), -sin(th), 0, d;
               sin(th)*cos(a), cos(th)*cos(a), -sin(a), -sin(a)*r;
               sin(th)*sin(a), cos(th)*sin(a), cos(a), cos(a)*r;
               0, 0, 0, 1];

        T = T * A_i;
    end
end