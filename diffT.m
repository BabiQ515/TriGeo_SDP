 
syms Tibeta invTibeta a ialpha d itheta ibeta Da Dialpha Dd Ditheta Dibeta

Tibeta=[cos(itheta),    -cos(ialpha)*sin(itheta),          sin(itheta)*sin(ialpha),  a*cos(itheta);
sin(itheta), cos(ialpha)*cos(itheta), -cos(itheta)*sin(ialpha), a*sin(itheta);
0, sin(ialpha),  cos(ialpha), d;
 0,  0, 0, 1];



DTi=inv(Tibeta)*diff(Tibeta, 'a')*Da+inv(Tibeta)*diff(Tibeta, 'ialpha')*Dialpha+inv(Tibeta)*diff(Tibeta, 'd')*Dd+inv(Tibeta)*diff(Tibeta, 'itheta')*Ditheta

DTi(1,1) = 0

DTi(1,2) = -Ditheta*cos(ialpha)

DTi(1,3) = Ditheta*sin(ialpha);
DTi(1,4) = Da
DTi(2,1) = Ditheta*cos(ialpha)
DTi(2,2) = 0
DTi(2,3) = -Dialpha
DTi(2,4) = Ditheta*(a*cos(ialpha))+ (Dd*sin(ialpha))
DTi(3,4) = (Dd*cos(ialpha)) - Ditheta*(a*sin(ialpha))


 


 
