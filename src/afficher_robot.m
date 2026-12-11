function afficher_robot(theta, robot)
    n = length(robot.a);
    T = eye(4);
    
    positions = zeros(3, n+1); 
    T_list = cell(1, n+1);
    T_list{1} = T;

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
        T_list{i+1} = T;
        positions(:,i+1) = T(1:3,4);
    end

    % Tracé du squelette (lignes noires)
    figure;
    hold on;
    axis equal;
    grid on;
    xlabel('X');
    ylabel('Y');
    zlabel('Z');
    title('Squelette du robot et repères des articulations');

    for i = 1:n
        % Segment noir entre les articulations
        plot3([positions(1,i), positions(1,i+1)], ...
              [positions(2,i), positions(2,i+1)], ...
              [positions(3,i), positions(3,i+1)], 'k-', 'LineWidth', 2);
    end

    % Tracé des repères (axes x/y/z en rouge/vert/bleu)
    l = 50;
    for i = 1:(n+1)
        Ti = T_list{i};
        O = Ti(1:3,4);
        x_axis = Ti(1:3,1);
        y_axis = Ti(1:3,2);
        z_axis = Ti(1:3,3); 

        quiver3(O(1), O(2), O(3), l*x_axis(1), l*x_axis(2), l*x_axis(3), 'r', 'LineWidth', 1.5);
        quiver3(O(1), O(2), O(3), l*y_axis(1), l*y_axis(2), l*y_axis(3), 'g', 'LineWidth', 1.5);
        quiver3(O(1), O(2), O(3), l*z_axis(1), l*z_axis(2), l*z_axis(3), 'b', 'LineWidth', 1.5);
    end

    view(3);
    hold off;
end
