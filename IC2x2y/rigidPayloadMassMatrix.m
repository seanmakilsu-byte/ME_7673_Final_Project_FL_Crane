function M = rigidPayloadMassMatrix(p,q,phi,l,m,Ix,Iy,Iz)
t2 = cos(p);
t3 = cos(phi);
t4 = sin(p);
t5 = sin(phi);
t6 = l.^2;
t10 = -Iy;
t7 = t2.^2;
t8 = t5.^2;
t9 = Iz.*t4;
t11 = Ix+t10;
t12 = t2.*t3.*t5.*t11;
M = reshape([Ix-Ix.*t8+Iy.*t8+m.*t6,t12,0.0,t12,m.*(t6.*t7.*cos(q).^2+t6.*t7.*sin(q).^2)+t4.*t9+Ix.*t7.*t8+Iy.*t3.^2.*t7,t9,0.0,t9,Iz],[3,3]);
end
