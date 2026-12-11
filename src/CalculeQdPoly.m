function qd = CalculeQdPoly(robot, Param, t)
    qi = Param.qi;
    qf = Param.qf;
    tf = Param.tf;

    n = length(qi);
    qd = zeros(1, n);

    for i = 1:n
        delta_q = qf(i) - qi(i);
        sign_q = sign(delta_q);
        delta_q = abs(delta_q);
        
        if t < 0 || t > tf(i)
            qd(i) = 0;
        else
            tau = t / tf(i);
            qd(i) = (delta_q / tf(i)) * (30*tau^2 - 60*tau^3 + 30*tau^4);
        end
    end
end

