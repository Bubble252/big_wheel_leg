function [Tout_r] = motor_sim(Tcmd,last_Tcmd,Vel,damping,max_T)
%模拟电机输出
%Tcmd 期望扭矩 last_Tcmd 用于做低通滤波
% Vel 电机转速 max_Vel电机最高转速 max_T电机堵转最高扭矩

Tdamp=-Vel*damping;
% Tout=last_Tcmd*(1-0.02)+Tcmd*0.02;
Tout=Tcmd;
if Tout>max_T
    Tout=max_T;
elseif Tout<-max_T
    Tout=-max_T;
end
if abs(Tdamp)>abs(Tout)
    if -Tdamp>Tout
        Tout_r=0;
    else
        Tout_r=Tout+Tdamp;
    end
else
    Tout_r=Tout+Tdamp;
end

end

