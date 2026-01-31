function [x,y] = rod_mass_center( x1,  y1,  x0,  y0,  lamda  )
x = (x1 - x0) * lamda + x0;
y = (y1 - y0) * lamda + y0;
end

