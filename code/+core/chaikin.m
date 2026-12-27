function P = chaikin(P, n)
%CHAIKIN corner-cutting smoothing (keeps the two end points)
for k = 1:n
    if size(P,1) < 3, break; end
    Q = zeros(2*(size(P,1)-1)+2, 2);
    Q(1,:) = P(1,:);
    m = 0;
    for i = 1:size(P,1)-1
        a = P(i,:); b = P(i+1,:);
        Q(2*i,   :) = 0.75*a + 0.25*b;
        Q(2*i+1, :) = 0.25*a + 0.75*b;
    end
    Q(end,:) = P(end,:);
    P = Q;
end
end
