function qdd = CalculeQddPoly(robot, Param, t)
    qi = Param.qi;
    qf = Param.qf;
    tf = Param.tf;

    n = length(qi);
    qdd = zeros(1, n);

    for i = 1:n
        delta_q = qf(i) - qi(i);
        delta_q = abs(delta_q);
        
        if t < 0 || t > tf(i)
            qdd(i) = 0;
        else
            tau = t / tf(i);
            qdd(i) = (delta_q / tf(i)^2) * (60*tau - 180*tau^2 + 120*tau^3);
        end
    end
end
