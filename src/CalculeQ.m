function q=CalculeQ(robot,Param,t)

qi = Param.qi;
qf = Param.qf;
t1 = Param.t1;
t2 = Param.t2;
tf = Param.tf;
vmax = Param.vmax;
amax = Param.amax;

n = length(qi);
q = zeros(1, n);

for i = 1:n
    delta_q = qf(i) - qi(i);
    s = sign(delta_q);
    delta_q = abs(delta_q);
    
    if t < 0
        q(i) = qi(i);
    elseif t <= t1(i)
        q(i) = qi(i) + s * 0.5 * amax(i) * t^2;
    elseif t <= (t1(i) + t2(i))
        q(i) = qi(i) + s * (0.5 * amax(i) * t1(i)^2 + vmax(i) * (t - t1(i)));
    elseif t <= tf(i)
        td = t - t1(i) - t2(i);
        q(i) = qf(i) - s * 0.5 * amax(i) * (tf(i) - t)^2;
    else
        q(i) = qf(i);
    end
end

end
