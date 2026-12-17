function C = compute_C(q)

C = subs(C_sym,[x,y,theta, alpha, sdx_s, dy_s, dtheta_s, dalpha_s, ds_s],q);

end