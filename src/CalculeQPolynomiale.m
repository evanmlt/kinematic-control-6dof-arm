function q = CalculeQPolynomiale(robot, Param, t)
   
    qi = Param.qi;
    qf = Param.qf;
    tf = Param.tf;

    n = length(qi);
    q = zeros(1, n);

    for i = 1:n
        delta_q = qf(i) - qi(i);
        
        if t < 0
            q(i) = qi(i);
        
        elseif t <= tf(i)
            tau = t / tf(i); 
            q(i) = qi(i) + delta_q * (10*tau^3 - 15*tau^4 + 6*tau^5);
        
        else
            q(i) = qf(i); 
        end
    end
end
