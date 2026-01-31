function K = getK(Ll,Lr,Lwl,Lbl,Lwr,Lbr,Ill,Ilr,ml,Rw,Rl,Lc,mw,mb,Iw,Ib,Iz,g)
%GETK 根据左右腿长算反馈矩阵K
%定义变量
%状态变量x=[s d(s) phi d(phi) theta_l_l d(theta_l_l) 
% theta_l_r d(theta_l_r) theta_b d(theta_b)]T
%控制变量（输入）u=[Tlwl Tlwr Tbll Tblr]
syms s d_s dd_s;%s：机器人在自然坐标系下的水平移动距离
syms phi d_phi dd_phi;%phi：机体偏航角
syms theta_l_l d_theta_l_l dd_theta_l_l;%theta_l_l 左腿斜倾角
syms theta_l_r d_theta_l_r dd_theta_l_r;%theta_l_r 右腿斜倾角
syms theta_b d_theta_b dd_theta_b;%theta_b   机体俯仰角
%Tlwl 左腿对左驱动轮的扭矩
%Tlwr 右腿对右驱动轮的扭矩
%Tbll 左关节对左腿的扭矩
%Tblr 右关节对右腿的扭矩
syms Tlwl Tlwr Tbll Tblr;
%定义其他变量
syms theta_w_l d_theta_w_l dd_theta_w_l theta_w_r d_theta_w_r dd_theta_w_r; %左右轮转角以及1、2阶导数
syms sb d_sb dd_sb; %机体质心在自然坐标系下的水平移动距离
syms hb d_hb dd_hb; %机体质心在自然坐标系下的竖直移动距离
syms sll d_sll dd_sll slr d_slr dd_slr; %左右腿质心在自然坐标系下的水平移动距离
syms hll d_hll dd_hll hlr d_hlr dd_hlr; %左右腿质心在自然坐标系下的竖直移动距离
syms fl  fr ; %左右轮子收到地面的摩擦力
syms Fwsl Fwsr;%左右驱动轮对腿水平方向作用力
syms Fwhl Fwhr;%左右驱动轮对腿竖直方向作用力
syms Fbsl Fbsr;%左右腿对机体水平方向的作用力
syms Fbhl Fbhr;%左右腿对机体竖直方向的作用力
% 运动学方程
dd_s=Rw/2*(dd_theta_w_r+dd_theta_w_l);
dd_phi=Rw/(2*Rl)*(dd_theta_w_r-dd_theta_w_l) ... 
       -Ll/(2*Rl)*cos(theta_l_l)*dd_theta_l_l ...
       +Lr/(2*Rl)*cos(theta_l_r)*dd_theta_l_r ...
       +Ll/(2*Rl)*sin(theta_l_l)*(d_theta_l_l^2) ...
       -Lr/(2*Rl)*sin(theta_l_r)*(d_theta_l_r^2);
dd_sb=Rw/2*(dd_theta_w_r+dd_theta_w_l) ...
      +Ll/2*cos(theta_l_l)*dd_theta_l_l ...
      +Lr/2*cos(theta_l_r)*dd_theta_l_r ...
      -Ll/2*sin(theta_l_l)*(d_theta_l_l^2) ...
      -Lr/2*sin(theta_l_r)*(d_theta_l_r^2) ...
      +Lc*cos(theta_b)*dd_theta_b - Lc*sin(theta_b)*d_theta_b^2;
dd_hb=-Ll/2*sin(theta_l_l)*dd_theta_l_l ...
      -Lr/2*sin(theta_l_r)*dd_theta_l_r ...
      -Ll/2*cos(theta_l_l)*(d_theta_l_l^2) ...
      -Lr/2*cos(theta_l_r)*(d_theta_l_r^2) ...
      -Lc*sin(theta_b)*dd_theta_b - Lc*cos(theta_b)*d_theta_b^2;
dd_sll=Rw*dd_theta_w_l ...
       +Lwl*cos(theta_l_l)*dd_theta_l_l ...
       -Lwl*sin(theta_l_l)*(d_theta_l_l^2);
dd_slr=Rw*dd_theta_w_r ...
       +Lwr*cos(theta_l_r)*dd_theta_l_r ...
       -Lwr*sin(theta_l_r)*(d_theta_l_r^2);
dd_hll=dd_hb+Lbl*sin(theta_l_l)*dd_theta_l_l ...
       +Lbl*cos(theta_l_l)*(d_theta_l_l^2) ...
       +Lc*sin(theta_b)*dd_theta_b + Lc*cos(theta_b)*d_theta_b^2;
dd_hlr=dd_hb+Lbr*sin(theta_l_r)*dd_theta_l_r ...
       +Lbr*cos(theta_l_r)*(d_theta_l_r^2) ...
       +Lc*sin(theta_b)*dd_theta_b + Lc*cos(theta_b)*d_theta_b^2;
%根据动力学方程求约束力
Fbhl=(1/2)*(dd_hb*mb+g*mb+dd_hlr*ml-dd_hll*ml);
Fbhr=(1/2)*(dd_hb*mb+g*mb-dd_hlr*ml+dd_hll*ml);
Fwhl=dd_hll*ml+ml*g+Fbhl;
Fwhr=dd_hlr*ml+ml*g+Fbhr;
Fbsl=(1/2)*(dd_sb*mb-Iz/Rl*dd_phi+(dd_theta_w_r-dd_theta_w_l)*Rw*mw+(dd_slr-dd_sll)*ml);
Fbsr=(1/2)*(dd_sb*mb+Iz/Rl*dd_phi-(dd_theta_w_r-dd_theta_w_l)*Rw*mw-(dd_slr-dd_sll)*ml);
Fwsl=dd_sll*ml+Fbsl;
Fwsr=dd_slr*ml+Fbsr;
fl=dd_theta_w_l*Rw*mw+Fwsl;
fr=dd_theta_w_r*Rw*mw+Fwsr;
%剩余的动力学方程
f1 = Iw*dd_theta_w_l==Tlwl-fl*Rw;
f2 = Iw*dd_theta_w_r==Tlwr-fr*Rw;
f3 = Ill*dd_theta_l_l==(Fwhl*Lwl+Fbhl*Lbl)*sin(theta_l_l) ...
                        -(Fwsl*Lwl+Fbsl*Lbl)*cos(theta_l_l) ...
                        -Tlwl+Tbll;
f4 = Ilr*dd_theta_l_r==(Fwhr*Lwr+Fbhr*Lbr)*sin(theta_l_r) ...
                        -(Fwsr*Lwr+Fbsr*Lbr)*cos(theta_l_r) ...
                        -Tlwr+Tblr;
f5 = Ib*dd_theta_b==-(Tbll+Tblr)...
                     -(Fbsl+Fbsr)*Lc*cos(theta_b) ...
                     +(Fbhl+Fbhr)*Lc*sin(theta_b);

dx_part=[dd_theta_w_l dd_theta_w_r dd_theta_l_l dd_theta_l_r dd_theta_b];
fx=[f1 f2 f3 f4 f5];
syms d2_theta_w_l d2_theta_w_r d2_theta_l_l d2_theta_l_r d2_theta_b;
[d2_theta_w_l, d2_theta_w_r, d2_theta_l_l, d2_theta_l_r, d2_theta_b]=solve(fx,dx_part);
a25=Rw/2*(diff(d2_theta_w_l,theta_l_l)+diff(d2_theta_w_r,theta_l_l));
a27=Rw/2*(diff(d2_theta_w_l,theta_l_r)+diff(d2_theta_w_r,theta_l_r));
a29=Rw/2*(diff(d2_theta_w_l,theta_b)+diff(d2_theta_w_r,theta_b));
a45=Rw/(2*Rl)*(-diff(d2_theta_w_l,theta_l_l)+diff(d2_theta_w_r,theta_l_l)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,theta_l_l) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,theta_l_l);
a47=Rw/(2*Rl)*(-diff(d2_theta_w_l,theta_l_r)+diff(d2_theta_w_r,theta_l_r)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,theta_l_r) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,theta_l_r);
a49=Rw/(2*Rl)*(-diff(d2_theta_w_l,theta_b)+diff(d2_theta_w_r,theta_b)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,theta_b) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,theta_b);
a65=diff(d2_theta_l_l,theta_l_l);
a67=diff(d2_theta_l_l,theta_l_r);
a69=diff(d2_theta_l_l,theta_b);
a85=diff(d2_theta_l_r,theta_l_l);
a87=diff(d2_theta_l_r,theta_l_r);
a89=diff(d2_theta_l_r,theta_b);
a105=diff(d2_theta_b,theta_l_l);
a107=diff(d2_theta_b,theta_l_r);
a109=diff(d2_theta_b,theta_b);
b21=Rw/2*(diff(d2_theta_w_l,Tlwl)+diff(d2_theta_w_r,Tlwl));
b22=Rw/2*(diff(d2_theta_w_l,Tlwr)+diff(d2_theta_w_r,Tlwr));
b23=Rw/2*(diff(d2_theta_w_l,Tbll)+diff(d2_theta_w_r,Tbll));
b24=Rw/2*(diff(d2_theta_w_l,Tblr)+diff(d2_theta_w_r,Tblr));
b41=Rw/(2*Rl)*(-diff(d2_theta_w_l,Tlwl)+diff(d2_theta_w_r,Tlwl)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,Tlwl) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,Tlwl);
b42=Rw/(2*Rl)*(-diff(d2_theta_w_l,Tlwr)+diff(d2_theta_w_r,Tlwr)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,Tlwr) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,Tlwr);
b43=Rw/(2*Rl)*(-diff(d2_theta_w_l,Tbll)+diff(d2_theta_w_r,Tbll)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,Tbll) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,Tbll);
b44=Rw/(2*Rl)*(-diff(d2_theta_w_l,Tblr)+diff(d2_theta_w_r,Tblr)) ...
    -Ll/(2*Rl)*diff(d2_theta_l_l,Tblr) ...
    +Lr/(2*Rl)*diff(d2_theta_l_r,Tblr);
b61=diff(d2_theta_l_l,Tlwl);
b62=diff(d2_theta_l_l,Tlwr);
b63=diff(d2_theta_l_l,Tbll);
b64=diff(d2_theta_l_l,Tblr);
b81=diff(d2_theta_l_r,Tlwl);
b82=diff(d2_theta_l_r,Tlwr);
b83=diff(d2_theta_l_r,Tbll);
b84=diff(d2_theta_l_r,Tblr);
b101=diff(d2_theta_b,Tlwl);
b102=diff(d2_theta_b,Tlwr);
b103=diff(d2_theta_b,Tbll);
b104=diff(d2_theta_b,Tblr);
A_sym=sym(zeros(10,10));
B_sym=sym(zeros(10,4));
A_sym(2,5)=a25;A_sym(2,7)=a27;A_sym(2,9)=a29;
A_sym(4,5)=a45;A_sym(4,7)=a47;A_sym(4,9)=a49;
A_sym(6,5)=a65;A_sym(6,7)=a67;A_sym(6,9)=a69;
A_sym(8,5)=a85;A_sym(8,7)=a87;A_sym(8,9)=a89;
A_sym(10,5)=a105;A_sym(10,7)=a107;A_sym(10,9)=a109;
B_sym(2,1)=b21;B_sym(2,2)=b22;B_sym(2,3)=b23;B_sym(2,4)=b24;
B_sym(4,1)=b41;B_sym(4,2)=b42;B_sym(4,3)=b43;B_sym(4,4)=b44;
B_sym(6,1)=b61;B_sym(6,2)=b62;B_sym(6,3)=b63;B_sym(6,4)=b64;
B_sym(8,1)=b81;B_sym(8,2)=b82;B_sym(8,3)=b83;B_sym(8,4)=b84;
B_sym(10,1)=b101;B_sym(10,2)=b102;B_sym(10,3)=b103;B_sym(10,4)=b104;
A=zeros(10,10);
B=zeros(10,4);
x=[s d_s phi d_phi theta_l_l d_theta_l_l theta_l_r d_theta_l_r theta_b d_theta_b];
u=[Tlwl Tlwr Tbll Tblr];
x0=[0 0 0 0 0 0 0 0 0 0];
u0=[0 0 0 0];
A_sym=subs(A_sym,x,x0);
A_sym=subs(A_sym,u,u0);
A=double(A_sym);
A(1,2)=1;A(3,4)=1;A(5,6)=1;A(7,8)=1;A(9,10)=1;
B_sym=subs(B_sym,x,x0);
B_sym=subs(B_sym,u,u0);
B=double(B_sym);
% Co=ctrb(A,B);
% rank_Co=rank(Co);
% Q=[ 160,0,0,0,0,0,0,0,0,0;
%     0,2,0,0,0,0,0,0,0,0;
%     0,0,5,0,0,0,0,0,0,0;
%     0,0,0,1,0,0,0,0,0,0;
%     0,0,0,0,1,0,0,0,0,0;
%     0,0,0,0,0,1,0,0,0,0;
%     0,0,0,0,0,0,1,0,0,0;
%     0,0,0,0,0,0,0,1,0,0;
%     0,0,0,0,0,0,0,0,600,0;
%     0,0,0,0,0,0,0,0,0,2;
%     ];
% R=[28 0 0 0;
%     0 28 0 0;
%     0 0 1.4 0;
%     0 0 0 1.4];
Q=[ 400,0,0,0,0,0,0,0,0,0;
    0,100,0,0,0,0,0,0,0,0;
    0,0,300,0,0,0,0,0,0,0;
    0,0,0,30,0,0,0,0,0,0;
    0,0,0,0,100,0,0,0,0,0;
    0,0,0,0,0,50,0,0,0,0;
    0,0,0,0,0,0,100,0,0,0;
    0,0,0,0,0,0,0,50,0,0;
    0,0,0,0,0,0,0,0,3000,0;
    0,0,0,0,0,0,0,0,0,200;
    ];
R=[7.5 0 0 0;
    0 7.5 0 0;
    0 0 1 0;
    0 0 0 1];
% Q=[ 6,0,0,0,0,0,0,0,0,0;
%     0,1,0,0,0,0,0,0,0,0;
%     0,0,300,0,0,0,0,0,0,0;
%     0,0,0,30,0,0,0,0,0,0;
%     0,0,0,0,200,0,0,0,0,0;
%     0,0,0,0,0,100,0,0,0,0;
%     0,0,0,0,0,0,200,0,0,0;
%     0,0,0,0,0,0,0,100,0,0;
%     0,0,0,0,0,0,0,0,3000,0;
%     0,0,0,0,0,0,0,0,0,100;
%     ];
% R=[7.5 0 0 0;
%     0 7.5 0 0;
%     0 0 1.7 0;
%     0 0 0 1.7];
N=[0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    0,0,0,0;
    ];
K=lqr(A,B,Q,R,N);
end

