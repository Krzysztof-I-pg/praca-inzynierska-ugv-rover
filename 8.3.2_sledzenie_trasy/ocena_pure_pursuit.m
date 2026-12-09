function wynik = ocena_pure_pursuit(Ld)
% Ocena przejazdu modelu pure_pursuit.slx (uruchamiać po zatrzymaniu symulacji).
% Uchyb = odległość pozycji z /odom od trasy zadanej, jak w wizualizacja.m.
% Wielkości liczone do chwili, w której robot zbliżył się do celu na 0,15 m
% (tolerancja z bloku stop_at_goal).
TOLERANCJA_CELU = 0.15;   % [m]
SKALA_UCHYBU = 0.2;       % [m], ta sama skala kolorów dla każdego L_d

start = evalin('base', 'punkt_startowy');
trasa = evalin('base', 'pathForRobot') + start;
mapa = evalin('base', 'map');
v = squeeze(evalin('base', 'aktualna_pozycja.signals.values'));
if size(v,1) == 3, v = v'; end            % 3xN -> Nx3
i0 = find(any(v ~= 0, 2), 1);              % pierwsza wiadomość z /odom
xy = v(i0:end, 1:2) + start;

cel = trasa(end,:);
do_celu = vecnorm(xy - cel, 2, 2);
k = find(do_celu < TOLERANCJA_CELU, 1);
dojechal = ~isempty(k);
if ~dojechal, k = size(xy,1); end
xy_j = xy(1:k,:);

gesta = zageszczenie(trasa);
uchyb = zeros(k,1);
for i = 1:k
    uchyb(i) = min(vecnorm(gesta - xy_j(i,:), 2, 2));
end
ds = [0; vecnorm(diff(xy_j), 2, 2)];       % droga między kolejnymi próbkami

[w, kol] = find(getOccupancy(mapa));
przeszkody = grid2world(mapa, [w kol]);
odstep = inf;
for i = 1:k
    odstep = min(odstep, min(vecnorm(przeszkody - xy_j(i,:), 2, 2)));
end

wynik.Ld = Ld;
wynik.dojechal = dojechal;
wynik.uchyb_sredni_m = sum(uchyb .* ds) / sum(ds);   % średnia wzdłuż przejechanej drogi
wynik.uchyb_max_m = max(uchyb);
wynik.odstep_min_m = odstep;
wynik.blad_koncowy_m = do_celu(end);
wynik.start_odom = v(i0, 1:2);
wynik.xy = xy;
wynik.uchyb = uchyb;
wynik.trasa = trasa;

fprintf("L_d = %.2f m, dojechał do celu: %d\n", Ld, dojechal);
fprintf("Start robota z /odom: (%.3f, %.3f) m\n", wynik.start_odom);
fprintf("Uchyb średni (wzdłuż drogi): %.3f m, maksymalny: %.3f m\n", wynik.uchyb_sredni_m, wynik.uchyb_max_m);
fprintf("Najmniejsza odległość środka robota od przeszkody: %.3f m\n", odstep);
fprintf("Odległość od celu po zatrzymaniu: %.3f m\n", wynik.blad_koncowy_m);

figure;
show(mapa); hold on;
h1 = plot(trasa(:,1), trasa(:,2), 'k-', 'LineWidth', 1.5);
h2 = scatter(xy_j(:,1), xy_j(:,2), 20, uchyb, 'filled', 'MarkerEdgeColor', 'none');
colormap('jet'); clim([0 SKALA_UCHYBU]);
cb = colorbar; cb.Label.String = 'uchyb [m]';
legend([h1 h2], {'trasa zadana (A* + LoS)', 'trajektoria z /odom'}, 'Location', 'northeast');
title(sprintf("Pure Pursuit, L_d = %.1f m", Ld));
hold off;

nazwa = sprintf("test_pp_Ld%02d_%s", round(10*Ld), string(datetime("now", "Format", "yyyyMMdd_HHmmss")));
save(nazwa + ".mat", "wynik");
exportgraphics(gcf, nazwa + ".png");
end

function g = zageszczenie(p)
% punkty co 1 cm wzdłuż trasy (jak w wizualizacja.m)
g = p(1,:);
for i = 1:size(p,1)-1
    n = max(2, ceil(norm(p(i+1,:) - p(i,:)) / 0.01));
    g = [g; linspace(p(i,1), p(i+1,1), n)', linspace(p(i,2), p(i+1,2), n)']; %#ok<AGROW>
end
end
