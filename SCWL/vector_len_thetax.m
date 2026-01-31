function [len,thetax]=vector_len_thetax(x1,y1,x0,y0)
%求P0P1向量的长度和与x轴正方向的夹角
len=sqrt((x1-x0)*(x1-x0)+(y1-y0)*(y1-y0));
thetax=atan2(y1-y0,x1-x0);