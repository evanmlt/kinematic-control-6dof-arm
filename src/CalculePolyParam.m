function Param = CalculePolyParam(robot, qi, qf, duree)
    n = length(qi);
    Param.qi = qi;
    Param.qf = qf;
    Param.tf = duree * ones(1, n);
end
