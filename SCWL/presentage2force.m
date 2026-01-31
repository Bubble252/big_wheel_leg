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
