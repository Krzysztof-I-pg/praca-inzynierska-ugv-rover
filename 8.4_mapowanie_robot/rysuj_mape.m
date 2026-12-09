function rysuj_mape(plik, plik_png)
% RYSUJ_MAPE  Rysunek mapy zapisanej przez model mapowania (zajęte czarne, nieznane szare,
%   wolne białe; progi prog_zajeta i prog_wolna z modelu mapowania), w metrach, ze startem.
%   rysuj_mape("mapa_terenu_20261208_121624.mat", "rys_test_mapa_pokoj.png")
m = load(plik);
res = double(m.res);  ox = double(m.ox);  oy = double(m.oy);  b = double(m.bb);
[ny, nx] = size(m.L);
xs = ox + ((1:nx) - 0.5) * res;  ys = oy + ((1:ny) - 0.5) * res;
obraz = ones(ny, nx);  obraz(m.L < -0.35) = 2;  obraz(m.L > 0.6) = 0;
f = figure('Color', 'w');
imagesc(xs(b(3):b(4)), ys(b(1):b(2)), obraz(b(1):b(2), b(3):b(4)), [0 2]);
colormap([0 0 0; 0.6 0.6 0.6; 1 1 1]);
set(gca, 'YDir', 'normal');  axis equal tight;  hold on;
plot(0, 0, 'b^', 'MarkerFaceColor', 'b');
legend("start", 'Location', 'northoutside', 'Box', 'off');
xlabel('x [m]');  ylabel('y [m]');
exportgraphics(f, plik_png, 'Resolution', 200);
fprintf("komórki wolne: %.1f m^2\n", nnz(m.L < -0.35) * res^2);
end
