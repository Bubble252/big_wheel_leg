#include "leg_mechanical.h"
#include "math.h"
#include "user_mat.h"
#include "string.h"

//始末两点坐标加比例求单根杆的质心坐标 x0,y0起始点 x1,y1末端点
void rod_mass_center(double x1, double y1, double x0, double y0, double lamda, double *x, double *y)
{
    *x = (x1 - x0) * lamda + x0;
    *y = (y1 - y0) * lamda + y0;
}
//并联腿的运动学
void leg_kinematics(double phi1, double phi2, double L1a, double L2a, double L1u, double L2u, double L1d, double L2d,
                    double m1u, double m2u, double m1d, double m2d, double lamda_1u, double lamda_2u, double lamda_1d, double lamda_2d,
                    double *l, double *theta, double *Jf, double *Ji, double *Jmc_phi12, double *Jmc_ltheta)
{
    double x_B1 = -L1u * cos(phi1);
    double y_B1 = -L1u * sin(phi1);
    double x_B2 = -(L1a + L2a) + L2u * cos(phi2);
    double y_B2 = -L2u * sin(phi2);
    double a_0 = x_B1 - x_B2;
    double b_0 = y_B2 - y_B1;
    double phi3 = asin((L2d * L2d - a_0 * a_0 - b_0 * b_0 - L1d * L1d) / (sqrt(pow(2 * b_0 * L1d, 2) + pow(2 * a_0 * L1d, 2)))) + atan2(a_0, b_0);
    double x_C = x_B1 - L1d * cos(phi3);
    double y_C = y_B1 - L1d * sin(phi3);
    *l = sqrt(pow(x_C + L1a, 2) + y_C * y_C);
    *theta = asin((-L1a - x_C) / (*l));
    // double M[2 + 4] = {2, 2,
    //                    0, 0, 0, 0};
    double X_B1 = -L1u * cos(phi1);
    double Y_B1 = -L1u * sin(phi1);
    double X_B2 = -(L1a + L2a) + L2u * cos(phi2);
    double Y_B2 = -L2u * sin(phi2);
    double A0 = X_B1 - X_B2;
    double B0 = Y_B2 - Y_B1;
    phi3 = asin((L2d * L2d - A0 * A0 - B0 * B0 - L1d * L1d) / (sqrt(pow(2 * B0 * L1d, 2) + pow(2 * A0 * L1d, 2)))) + atan2(A0, B0);
    double A1 = X_B1 - X_B2 - L1d * cos(phi3);
    double B1 = Y_B2 - Y_B1 + L1d * sin(phi3);
    double C0 = L1d * sin(phi3) / (A1 * L1d * sin(phi3) + B1 * L1d * cos(phi3));
    double D0 = -L1d * cos(phi3) / (A1 * L1d * sin(phi3) + B1 * L1d * cos(phi3));
    double M11_shousuan = (1 - A1 * C0) * L1u * sin(phi1) - B1 * C0 * L1u * cos(phi1);
    double M12_shousuan = -A1 * C0 * L2u * sin(phi2) + B1 * C0 * L2u * cos(phi2);
    double M21_shousuan = -A1 * D0 * L1u * sin(phi1) - (1 + B1 * D0) * L1u * cos(phi1);
    double M22_shousuan = -A1 * D0 * L2u * sin(phi2) + B1 * D0 * L2u * cos(phi2);
    // M[2 + 0] = M11_shousuan;
    // M[2 + 1] = M12_shousuan;
    // M[2 + 2] = M21_shousuan;
    // M[2 + 3] = M22_shousuan;

    double s = sin(*theta);
    double c = cos(*theta);
    double M11 = M11_shousuan;
    double M12 = M12_shousuan;
    double M21 = M21_shousuan;
    double M22 = M22_shousuan;
    Jf[2 + 0] = -s * M11 - c * M21;
    Jf[2 + 1] = -s * M12 - c * M22;
    Jf[2 + 2] = (-c * M11 + s * M21) / (*l);
    Jf[2 + 3] = (-c * M12 + s * M22) / (*l);
    user_mat_inverse(Jf, Ji);
    double dxT_dphi1 = 0;
    double dyT_dphi1 = 0;
    double dxB1_dphi1 = L1u * sin(phi1);
    double dyB1_dphi1 = -L1u * cos(phi1);
    double dxB2_dphi1 = 0;
    double dyB2_dphi1 = 0;
    double dxC_dphi1 = M11;
    double dyC_dphi1 = M21;
    double dxT_dphi2 = 0;
    double dyT_dphi2 = 0;
    double dxB1_dphi2 = 0;
    double dyB1_dphi2 = 0;
    double dxB2_dphi2 = -L2u * sin(phi2);
    double dyB2_dphi2 = -L2u * cos(phi2);
    double dxC_dphi2 = M12;
    double dyC_dphi2 = M22;
    double dx1u_dphi1 = 0;
    double dy1u_dphi1 = 0;
    double dx2u_dphi1 = 0;
    double dy2u_dphi1 = 0;
    double dx1d_dphi1 = 0;
    double dy1d_dphi1 = 0;
    double dx2d_dphi1 = 0;
    double dy2d_dphi1 = 0;
    double dx1u_dphi2 = 0;
    double dy1u_dphi2 = 0;
    double dx2u_dphi2 = 0;
    double dy2u_dphi2 = 0;
    double dx1d_dphi2 = 0;
    double dy1d_dphi2 = 0;
    double dx2d_dphi2 = 0;
    double dy2d_dphi2 = 0;
    //由于偏导计算是线性运算，可以用类似的求解公式
    rod_mass_center(dxB1_dphi1, dyB1_dphi1, 0, 0, lamda_1u, &dx1u_dphi1, &dy1u_dphi1);
    rod_mass_center(dxC_dphi1, dyC_dphi1, dxB1_dphi1, dyB1_dphi1, lamda_1d, &dx1d_dphi1, &dy1d_dphi1);
    rod_mass_center(dxB2_dphi1, dyB2_dphi1, dxT_dphi1, dyT_dphi1, lamda_2u, &dx2u_dphi1, &dy2u_dphi1);
    rod_mass_center(dxC_dphi1, dyC_dphi1, dxB2_dphi1, dyB2_dphi1, lamda_2d, &dx2d_dphi1, &dy2d_dphi1);
    rod_mass_center(dxB1_dphi2, dyB1_dphi2, 0, 0, lamda_1u, &dx1u_dphi2, &dy1u_dphi2);
    rod_mass_center(dxC_dphi2, dyC_dphi2, dxB1_dphi2, dyB1_dphi2, lamda_1d, &dx1d_dphi2, &dy1d_dphi2);
    rod_mass_center(dxB2_dphi2, dyB2_dphi2, dxT_dphi2, dyT_dphi2, lamda_2u, &dx2u_dphi2, &dy2u_dphi2);
    rod_mass_center(dxC_dphi2, dyC_dphi2, dxB2_dphi2, dyB2_dphi2, lamda_2d, &dx2d_dphi2, &dy2d_dphi2);
    double ml = m1u + m2u + m1d + m2d;
    double dxmc_dphi1 = (dx1u_dphi1 * m1u / ml + dx1d_dphi1 * m1d / ml + dx2u_dphi1 * m2u / ml + dx2d_dphi1 * m2d / ml);
    double dxmc_dphi2 = (dx1u_dphi2 * m1u / ml + dx1d_dphi2 * m1d / ml + dx2u_dphi2 * m2u / ml + dx2d_dphi2 * m2d / ml);
    double dymc_dphi1 = (dy1u_dphi1 * m1u / ml + dy1d_dphi1 * m1d / ml + dy2u_dphi1 * m2u / ml + dy2d_dphi1 * m2d / ml);
    double dymc_dphi2 = (dy1u_dphi2 * m1u / ml + dy1d_dphi2 * m1d / ml + dy2u_dphi2 * m2u / ml + dy2d_dphi2 * m2d / ml);
    Jmc_phi12[2 + 0] = dxmc_dphi1;
    Jmc_phi12[2 + 1] = dxmc_dphi2;
    Jmc_phi12[2 + 2] = dymc_dphi1;
    Jmc_phi12[2 + 3] = dymc_dphi2;
    double dphi1dl = Ji[2 + 0];
    double dphi1dtheta = Ji[2 + 1];
    double dphi2dl = Ji[2 + 2];
    double dphi2dtheta = Ji[2 + 3];
    double dxmcdl = dxmc_dphi1 * dphi1dl + dxmc_dphi2 * dphi2dl;
    double dxmcdtheta = dxmc_dphi1 * dphi1dtheta + dxmc_dphi2 * dphi2dtheta;
    double dymcdl = dymc_dphi1 * dphi1dl + dymc_dphi2 * dphi2dl;
    double dymcdtheta = dymc_dphi1 * dphi1dtheta + dymc_dphi2 * dphi2dtheta;

    Jmc_ltheta[2 + 0] = dxmcdl;
    Jmc_ltheta[2 + 1] = dymcdl;
    Jmc_ltheta[2 + 2] = dxmcdtheta;
    Jmc_ltheta[2 + 3] = dymcdtheta;
}

/*
function [T1out,T2out] = getTout(F_needed,Tbl_needed,ml,g,Jf,Jmc_phi12)
JfT=Jf';
T1out=(JfT(1,1)*F_needed+JfT(1,2)*Tbl_needed)-Jmc_phi12(2,1)*(-ml*g);
T2out=(JfT(2,1)*F_needed+JfT(2,2)*Tbl_needed)-Jmc_phi12(2,2)*(-ml*g);
end
*/
void getTout(double F_needed, double Tbl_needed, double ml, double g, double Jf[2 + 4], double Jmc_phi12[2 + 4], double *T1out, double *T2out)
{
    *T1out = (Jf[2 + 0] * F_needed + Jf[2 + 2] * Tbl_needed) - Jmc_phi12[2 + 2] * (-ml * g);
    *T2out = (Jf[2 + 1] * F_needed + Jf[2 + 3] * Tbl_needed) - Jmc_phi12[2 + 3] * (-ml * g);
}
/*
function [F,Tbl] = getFu(T1,T2,ml,g,Ji,Jmc_ltheta)
%静止状态求末端所受外力
JiT=Ji';
F=-(JiT(1,1)*T1+JiT(1,2)*T2)-Jmc_ltheta(2,1)*(-ml*g);
Tbl=-(JiT(2,1)*T1+JiT(2,2)*T2)-Jmc_ltheta(2,2)*(-ml*g);
end
*/
void getFu(double T1, double T2, double ml, double g, double Ji[2 + 4], double Jmc_ltheta[2 + 4], double *F, double *Tbl)
{
    *F = -(Ji[2 + 0] * T1 + Ji[2 + 2] * T2) - Jmc_ltheta[2 + 2] * (-ml * g);
    *Tbl = -(Ji[2 + 1] * T1 + Ji[2 + 3] * T2) - Jmc_ltheta[2 + 3] * (-ml * g);
}
/*
function [len,thetax]=vector_len_thetax(x1,y1,x0,y0)
%求P0P1向量的长度和与x轴正方向的夹角
len=sqrt((x1-x0)*(x1-x0)+(y1-y0)*(y1-y0));
thetax=atan2(y1-y0,x1-x0);
*/
void vector_len_thetax(double x1, double y1, double x0, double y0, double *len, double *thetax)
{
    *len = sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
    *thetax = atan2(y1 - y0, x1 - x0);
}
/*
function presentage=S0S1topresentage(S0S1,Ls,Lp_max)
Lp=S0S1-Ls;
presentage=1-Lp/Lp_max;
*/
void S0S1topresentage(double S0S1, double Ls, double Lp_max, double *presentage)
{
    double Lp = S0S1 - Ls;
    *presentage = 1 - Lp / Lp_max;
}
/*
function force = presentage2force(presentage)
x=[];y=[];
x=[x,0];y=[y,425];
x=[x,0.5];y=[y,493];
x=[x,0.83];y=[y,600];
p=polyfit(x,y,2);
a=p(1,1);
b=p(1,2);
c=p(1,3);
% testx=0:0.1:1;
% testy=polyval(p,testx);
% plot(testx,testy);
% axis([0,1,0,800]);
force=a*presentage*presentage+b*presentage+c;
//计算得到p=[ 226.7981   22.6009  425.0000]
*/
void presentage2force(double presentage, double *force)
{
    double a = 226.7981;
    double b = 22.6009;
    double c = 425.0000;
    *force = a * presentage * presentage + b * presentage + c;
}
//串联腿运动学
void leg_kinematics_2(double phi1, double phi2, double theta1, double d2, double d3, double d4, double d5, double Lu,
                      double Ld, double mLu, double mLd, double lamda_OB, double lamda_BC, double theta3, double OS0, double BS1,
                      double *l, double *theta, double *Jf, double *Ji, double *Jmc_phi12, double *Jmc_ltheta,
                      double *Js0_phi12, double *Js1_phi12, double *Js0_ltheta, double *Js1_ltheta, double *S0S1, double *phi_s)
{
    //%求l和theta
    double theta2 = acos((d2 * d2 + d4 * d4 - d5 * d5) / (2 * d2 * d4));
    double phi8 = 3.1415926 - phi1 - phi2;
    double b_poly = -cos(phi8 / 2) * 2 * d3;
    double a_poly = 1;
    double c_poly = d3 * d3 - d2 * d2;
    double d1 = (-b_poly + sqrt(b_poly * b_poly - 4 * a_poly * c_poly)) / 2 * a_poly;
    double phi7 = acos((d2 * d2 + d3 * d3 - d1 * d1) / (2 * d2 * d3));
    double phi3 = phi7 - theta2 + theta1; //%这个值在其他解算也会用到
    double dd1dphi8 = -sin(phi8 / 2) * d1 * d3 / (2 * d1 - cos(phi8 / 2) * 2 * d3);
    double dphi7dd1 = d1 / (d2 * d3 * sin(phi7));
    double dphi3dphi7 = 1;
    double dphi3dphi8 = dphi3dphi7 * dphi7dd1 * dd1dphi8;
    *l = sqrt(Lu * Lu + Ld * Ld - 2 * Lu * Ld * cos(phi3));
    *theta = phi1 - 3.1415926 / 2 + acos((Lu * Lu + (*l) * (*l) - Ld * Ld) / (2 * (*l) * Lu));
    //%求Jf和Ji
    /*%%%%这些值%%%%%*/
    double dxBdphi1 = -Lu * sin(phi1);
    double dxBdphi2 = 0;
    double dyBdphi1 = -Lu * cos(phi1);
    double dyBdphi2 = 0;
    double dphi3dphi1 = -dphi3dphi8;
    double dphi3dphi2 = -dphi3dphi8;
    /*%%%%在其他解算也会用到%%%%*/
    double dxCdphi1 = dxBdphi1 + Ld * sin(phi3 - phi1) * (dphi3dphi1 - 1);
    double dxCdphi2 = dxBdphi2 + Ld * sin(phi3 - phi1) * dphi3dphi2;
    double dyCdphi1 = dyBdphi1 - Ld * cos(phi3 - phi1) * (dphi3dphi1 - 1);
    double dyCdphi2 = dyBdphi2 - Ld * cos(phi3 - phi1) * dphi3dphi2;
    // double M[2 + 4] = {2, 2,
    //                    dxCdphi1, dxCdphi2,
    //                    dyCdphi1, dyCdphi2};
    // //创建临时2x2矩阵空间
    // double temp_22m[2 + 4] = {2, 2,
    //                           0, 0,
    //                           0, 0};
    double s = sin(*theta);
    double c = cos(*theta);
    double M11 = dxCdphi1;
    double M12 = dxCdphi2;
    double M21 = dyCdphi1;
    double M22 = dyCdphi2;
    Jf[2 + 0] = -s * M11 - c * M21;
    Jf[2 + 1] = -s * M12 - c * M22;
    Jf[2 + 2] = (-c * M11 + s * M21) / (*l);
    Jf[2 + 3] = (-c * M12 + s * M22) / (*l);
    user_mat_inverse(Jf, Ji);
    //%求腿部质心关于phi12和ltheta的雅各比矩阵
    double ml = mLu + mLd;
    double dxOdphi1 = 0;
    double dyOdphi1 = 0;
    double dxOBmcdphi1 = 0;
    double dyOBmcdphi1 = 0;
    double dxBCmcdphi1 = 0;
    double dyBCmcdphi1 = 0;
    rod_mass_center(dxBdphi1, dyBdphi1, dxOdphi1, dyOdphi1, lamda_OB, &dxOBmcdphi1, &dyOBmcdphi1);
    rod_mass_center(dxCdphi1, dyCdphi1, dxBdphi1, dyBdphi1, lamda_BC, &dxBCmcdphi1, &dyBCmcdphi1);
    double dxmcdphi1 = (mLu / ml) * dxOBmcdphi1 + (mLd / ml) * dxBCmcdphi1;
    double dymcdphi1 = (mLu / ml) * dyOBmcdphi1 + (mLd / ml) * dyBCmcdphi1;
    double dxOdphi2 = 0;
    double dyOdphi2 = 0;
    double dxOBmcdphi2 = 0;
    double dyOBmcdphi2 = 0;
    rod_mass_center(dxBdphi2, dyBdphi2, dxOdphi2, dyOdphi2, lamda_OB, &dxOBmcdphi2, &dyOBmcdphi2);
    double dxBCmcdphi2 = 0;
    double dyBCmcdphi2 = 0;
    rod_mass_center(dxCdphi2, dyCdphi2, dxBdphi2, dyBdphi2, lamda_BC, &dxBCmcdphi2, &dyBCmcdphi2);
    double dxmcdphi2 = (mLu / ml) * dxOBmcdphi2 + (mLd / ml) * dxBCmcdphi2;
    double dymcdphi2 = (mLu / ml) * dyOBmcdphi2 + (mLd / ml) * dyBCmcdphi2;
    Jmc_phi12[2 + 0] = dxmcdphi1;
    Jmc_phi12[2 + 1] = dxmcdphi2;
    Jmc_phi12[2 + 2] = dymcdphi1;
    Jmc_phi12[2 + 3] = dymcdphi2;
    double dphi1dl = Ji[2 + 0];
    double dphi1dtheta = Ji[2 + 1];
    double dphi2dl = Ji[2 + 2];
    double dphi2dtheta = Ji[2 + 3];
    double dxmcdl = dxmcdphi1 * dphi1dl + dxmcdphi2 * dphi2dl;
    double dxmcdtheta = dxmcdphi1 * dphi1dtheta + dxmcdphi2 * dphi2dtheta;
    double dymcdl = dymcdphi1 * dphi1dl + dymcdphi2 * dphi2dl;
    double dymcdtheta = dymcdphi1 * dphi1dtheta + dymcdphi2 * dphi2dtheta;
    Jmc_ltheta[2 + 0] = dxmcdl;
    Jmc_ltheta[2 + 1] = dymcdl;
    Jmc_ltheta[2 + 2] = dxmcdtheta;
    Jmc_ltheta[2 + 3] = dymcdtheta;
    //%氮气弹簧两端运动学
    //%S0的坐标
    double xS0 = OS0 * cos(phi1 + theta3);
    double yS0 = OS0 * (-sin(phi1 + theta3));
    //%B的坐标
    double xB = Lu * cos(phi1);
    double yB = -Lu * sin(phi1);
    //%S1的坐标
    double xS1 = xB - BS1 * cos(phi3 - phi1);
    double yS1 = yB - BS1 * sin(phi3 - phi1);
    //%求雅各比矩阵
    double dxS0dphi1 = -OS0 * sin(phi1 + theta3);
    double dyS0dphi1 = -OS0 * cos(phi1 + theta3);
    double dxS0dphi2 = 0;
    double dyS0dphi2 = 0;
    Js0_phi12[2 + 0] = dxS0dphi1;
    Js0_phi12[2 + 1] = dxS0dphi2;
    Js0_phi12[2 + 2] = dyS0dphi1;
    Js0_phi12[2 + 3] = dyS0dphi2;
    double dxS1dphi1 = dxBdphi1 + BS1 * sin(phi3 - phi1) * (dphi3dphi1 - 1);
    double dyS1dphi1 = dyBdphi1 - BS1 * cos(phi3 - phi1) * (dphi3dphi1 - 1);
    double dxS1dphi2 = dxBdphi2 + BS1 * sin(phi3 - phi1) * dphi3dphi2;
    double dyS1dphi2 = dyBdphi2 - BS1 * cos(phi3 - phi1) * dphi3dphi2;
    Js1_phi12[2 + 0] = dxS1dphi1;
    Js1_phi12[2 + 1] = dxS1dphi2;
    Js1_phi12[2 + 2] = dyS1dphi1;
    Js1_phi12[2 + 3] = dyS1dphi2;
    user_mat_multiply(Js0_phi12, Ji, Js0_ltheta);
    user_mat_multiply(Js1_phi12, Ji, Js1_ltheta);
    //%求|S0S1|和phi_s
    double temp_len = 0;
    double temp_thetax = 0;
    vector_len_thetax(xS1, yS1, xS0, yS0, &temp_len, &temp_thetax);
    *S0S1 = temp_len;
    *phi_s = -temp_thetax;
}
