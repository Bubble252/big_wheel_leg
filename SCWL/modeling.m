clc;
clear;
g=9.8;
dt=0.001;
%腿部运动学常数
theta1=164.7*pi/180;
d2=0.117;
d3=0.098;
d4=0.0665;
d5=0.182;
theta2=acos((d2^2+d4^2-d5^2)/(2*d2*d4));
theta2_degree=acos((d2^2+d4^2-d5^2)/(2*d2*d4))*180/pi;
Lu=d3+0.12;
Ld=0.26;
%腿部动力学常数
m1=0.05594;
m2=0.062524;
m3=0.041385;
m4=0.579508*0.7;
m5=0.0577;
m6=0.358546*0.7;
kgm2_to_gmm2=1000*1000*1000;
I1=80194.142/kgm2_to_gmm2;
I2=62198.792/kgm2_to_gmm2;
I3=1.186*1e5/kgm2_to_gmm2;
I4=2.62*1e6/kgm2_to_gmm2;
I5=60696.312/kgm2_to_gmm2;
I6=2.754*1e6/kgm2_to_gmm2;
mLu=m1+m2+m3+m4+m5+m6*d4/(Ld+d4);
mLd=m6*Ld/(Ld+d4);
lamda_OB=0.5;
lamda_BC=0.5;
%机体常数
Rw=0.0675;%驱动轮半径
Rl=0.5/2;%驱动轮距离除以2
Lc=0.025;%机体质心到腿关节xz平面距离(这里机体质心与腿部关节连线与z轴平行）m
mw=0.668;%驱动轮质量
ml=mLd+mLu;
mb=20/2;
Iw=0.0004656*3;%驱动轮转动惯量
% Ib=0.372204084;%机体俯仰转动惯量
Ib=0.3872204084/2;%机体俯仰转动惯量
Iz=0.308078099;%机体偏航转动惯量
%关于空气弹簧固定连杆
OS0=0.0465;
theta3=67.5*pi/180;
BS1=0.05;
Lp_max=0.08;%可压缩段长度上限
Ls=(0.225-Lp_max);
Ls0=Ls/2;
Ls1=Ls-Ls0;
syms l theta phi1 phi2;
%运动学正解
phi8=pi-phi1-phi2;
b=-cos(phi8/2)*2*d3;
a=1;
c=d3^2-d2^2;
d1=(-b+sqrt(b^2-4*a*c))/2*a;
phi7=acos((d2^2+d3^2-d1^2)/(2*d2*d3));
phi3=phi7-theta2+theta1;
l_phi=sqrt(Lu^2+Ld^2-2*Lu*Ld*cos(phi3));
theta_phi=phi1-pi/2+acos((Lu^2+l_phi^2-Ld^2)/(2*l_phi*Lu));
%运动学逆解
phi3=acos((Lu^2+Ld^2-l^2)/(2*Lu*Ld));
phi7=theta2-(theta1-phi3);
d1=sqrt(d2^2+d3^2-2*d2*d3*cos(phi7));
phi8=2*acos((d1^2+d3^2-d2^2)/(2*d1*d3));
phi1_ik=pi-(pi/2-theta)-acos((Lu^2+l^2-Ld^2)/(2*l*Lu));
phi2_ik=pi-phi8-phi1_ik;
%腿质心坐标解算
xO=0;yO=0;
xB=Lu*cos(phi1);yB=-Lu*sin(phi1);
xC=-l_phi*sin(theta_phi);yC=-l_phi*cos(theta_phi);
[xLu,yLu]=rod_mass_center(xB,yB,xO,yO,lamda_OB);
[xLd,yLd]=rod_mass_center(xC,yC,xB,yB,lamda_BC);
xmc=xLu*mLu/ml+xLd*mLd/ml;
ymc=yLu*mLu/ml+yLd*mLd/ml;
xmc=subs(xmc,[phi1,phi2],[phi1_ik,phi2_ik]);
ymc=subs(ymc,[phi1,phi2],[phi1_ik,phi2_ik]);
%腿部动力学参数解算
lamda_leg=ymc/yC;
%驱动轮到腿质心距离
Lw=(1-lamda_leg)*l;
Lw=subs(Lw,[phi1,phi2],[phi1_ik,phi2_ik]);
%腿部惯量计算
%大腿惯量的近似计算
[x1,y1]=rod_mass_center(-d3*cos(phi2_ik),-d3*sin(phi2_ik),0,0,0.5);
[x2,y2]=rod_mass_center(d1*cos(phi1_ik+phi8/2),-d1*sin(phi1_ik+phi8/2),-d3*cos(phi2_ik),-d3*sin(phi2_ik),0.5);
Dmc_1=sqrt((xLu-x1)^2+(yLu-y1)^2);
Dmc_2=sqrt((xLu-x2)^2+(yLu-y2)^2);
Dmc_5=Dmc_2;%这里是约等于,差不多相同
Iu=I3+I4+(I1+m1*Dmc_1^2)+(I2+m2*Dmc_2^2)+(I5+m5*Dmc_5^2);
Id=I6;
%整体腿部惯量
Dmc_Lu=sqrt((xmc-xLu)^2+(ymc-yLu)^2);
Dmc_Ld=sqrt((xmc-xLd)^2+(ymc-yLd)^2);
Il=Iu+mLu*Dmc_Lu^2+Id+mLd*Dmc_Ld^2;
Il=subs(Il,[phi1,phi2],[phi1_ik,phi2_ik]);
LK_pair_array=struct();
x_ll=[];
y_lr=[];
z_k=[];
% for i=1:9
%     Ll=0.12+0.02*i;
%     for j=1:9
%         Lr=0.12+0.02*j;
for i=1
    Ll=0.17;
    for j=1
        Lr=0.17;
        Lwl=double(subs(Lw,[l,theta],[Ll,0]));%左驱动轮到左腿质心距离
        Lbl=Ll-Lwl;%左腿关节到左腿质心距离
        Lwr=double(subs(Lw,[l,theta],[Lr,0]));%右驱动轮到右腿质心距离
        Lbr=Lr-Lwr;%右腿关节到右腿质心距离
        Ill=double(subs(Il,[l,theta],[Ll,0]));%左腿转动惯量
        Ilr=double(subs(Il,[l,theta],[Lr,0]));%右腿转动惯量
        K=getK(Ll,Lr,Lwl,Lbl,Lwr,Lbr,Ill,Ilr,ml,Rw,Rl,Lc,mw,mb,Iw,Ib,Iz,g);
        LK_pair_array((i-1)*5+j).Ll=Ll;
        LK_pair_array((i-1)*5+j).Lr=Lr;
        LK_pair_array((i-1)*5+j).K=K;
        x_ll=[x_ll;Ll];
        y_lr=[y_lr;Lr];
        z_k=[z_k;K];
    end
end
n=size(x_ll);
x_poly=[ones(n),x_ll,y_lr,x_ll.*y_lr,x_ll.^2,y_lr.^2];
[row,column]=size(K);
%K=K1+K2*Ll+K3*Lr+K4*Ll*Lr+K5*Ll^2+K6*Lr^2
Kk=struct();
K1=zeros(row,column);
K2=zeros(row,column);
K3=zeros(row,column);
K4=zeros(row,column);
K5=zeros(row,column);
K6=zeros(row,column);
Kk.Kk1=K1;
Kk.Kk2=K2;
Kk.Kk3=K3;
Kk.Kk4=K4;
Kk.Kk5=K5;
Kk.Kk6=K6;
for i=1:row
    for j=1:column
        z=[];
        for c=1:n(1,1)    
            z=[z;z_k(i+row*(c-1),j)];
        end
        b=regress(z,x_poly);
        Kk.Kk1(i,j)=b(1,1);
        Kk.Kk2(i,j)=b(2,1);
        Kk.Kk3(i,j)=b(3,1);
        Kk.Kk4(i,j)=b(4,1);
        Kk.Kk5(i,j)=b(5,1);
        Kk.Kk6(i,j)=b(6,1);
    end
end
clearvars -except dt mw Rl Rw mb ml g Kk z_k g...
    theta1 theta2 theta2_degree d2 d3 d4 d5 Lu Ld mLu mLd lamda_OB lamda_BC m1 m2 m3 m4 m5 m6 ...
    OS0 theta3 BS1 Ls0 Ls1 Ls Lp_max;


