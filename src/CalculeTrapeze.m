function Param=CalculeTrapeze(robot,qi,qf,duree)

    n = length(qi);
    Param.qi = qi;
    Param.qf = qf;
    Param.t1 = zeros(1, n);
    Param.t2 = zeros(1, n);
    Param.tf = zeros(1, n);
    Param.vmax = zeros(1, n);
    Param.amax = robot.amax;
    
    for i = 1:n
        delta_q = qf(i) - qi(i);
        s = sign(delta_q);
        delta_q = abs(delta_q);
        
        vmax = robot.vmax(i);
        amax = robot.amax(i);
        
        t1 = vmax / amax;
        d_acc = 0.5 * amax * t1^2;
        
        if 2 * d_acc > delta_q
            t1 = sqrt(delta_q / amax);
            tf = 2 * t1;
            vmax = amax * t1;
        else
            d_cst = delta_q - 2 * d_acc;
            t_cst = d_cst / vmax;
            tf = 2 * t1 + t_cst;
        end
        
        if duree > 0
            tf = duree;
            t1 = (amax * tf - sqrt((amax * tf)^2 - 4 * amax * delta_q)) / 2 / amax;
            t2 = tf - 2 * t1;
            vmax = amax * t1;
        else
            t2 = tf - 2 * t1;
        end
        
        Param.t1(i) = t1;
        Param.t2(i) = t2;
        Param.tf(i) = tf;
        Param.vmax(i) = vmax;
    end

end
