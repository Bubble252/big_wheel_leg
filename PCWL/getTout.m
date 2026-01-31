function [T1out,T2out] = getTout(F_needed,Tbl_needed,ml,g,Jf,Jmc_phi12)
JfT=Jf';
T1out=(JfT(1,1)*F_needed+JfT(1,2)*Tbl_needed)-Jmc_phi12(2,1)*(-ml*g);
T2out=(JfT(2,1)*F_needed+JfT(2,2)*Tbl_needed)-Jmc_phi12(2,2)*(-ml*g);
end

