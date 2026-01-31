function [F,Tbl] = getFu(T1,T2,ml,g,Ji,Jmc_ltheta)
%静止状态求末端所受外力
JiT=Ji';
F=-(JiT(1,1)*T1+JiT(1,2)*T2)-Jmc_ltheta(2,1)*(-ml*g);
Tbl=-(JiT(2,1)*T1+JiT(2,2)*T2)-Jmc_ltheta(2,2)*(-ml*g);
end

