E = core.env_load('E2');
par = core.default_params();
fprintf('S=(%g,%g) T=(%g,%g)\n', E.S, E.T);
for q = {[96.2 250.9], [98.2 250.8], [100 250]}
  qq = q{1};
  for T = [10000 1946.8 3226 45.4 75.3 1]
     [F,U,aux] = core.apf_force(qq, E.T, E, par, T);
     fprintf('q=(%g,%g) T=%g |F|=%.4g dir=(%.3f,%.3f) rho=%.1f\n', qq, T, norm(F), F(1)/norm(F), F(2)/norm(F), aux.rho);
  end
end
