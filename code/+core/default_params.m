function par = default_params()
%DEFAULT_PARAMS parameters reported in Section 4.1 of the paper
par.xi      = 1;         % attractive gain
par.eta     = 3;         % repulsive gain
par.kRep    = 6e6;       % calibration factor of the repulsive term (see report)
par.tPow    = 1.0;       % temperature exponent of the repulsive term
par.temperHold = 25;     % steps held while tempering
par.wClear  = 25;
par.wEdge   = 200;      % penalty when hugging the map border
par.edgeScale = 25;     % dm, decay length of the border penalty        % weight of the clearance penalty in module B
par.useSensor = 1;       % five range sensors of Fig. 5
par.sigma0  = 100;       % attractive distance threshold (dm)
par.rho0    = 50;        % obstacle influence radius (dm)
par.T0      = 10000;     % initial temperature
par.alpha   = 0.98;      % cooling factor
par.step    = 2.0;       % step length (dm)
par.goalTol = 3.0;       % goal tolerance (dm)
par.radius  = 4.0;       % robot radius / safety clearance (dm)
par.maxIter = 2500;
par.patience = 80;
end
