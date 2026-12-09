function T = porownanie_ze_swiatem()
% Porównanie map z eksploracji (pliki test_eksploracja_*.mat w bieżącym folderze)
% ze światem Gazebo (ugv_gazebo/models/world/model.sdf) oraz odległość robota
% od przeszkód w czasie jazdy.
% Przeszkody to przekrój brył kolizyjnych świata na wysokości 0,2 m; każdy
% przekrój na wysokości od 0,11 do 0,42 m daje ten sam zestaw przeszkód.
% Stoły nie są w świecie statyczne, więc robot mógł je przesunąć.
POL_SZEROKOSCI = 0.115;   % połowa szerokości robota (ok. 23 cm) [m]

% prostokąty: [x y dlugosc_x dlugosc_y kurs], [m] i [rad], z pliku model.sdf
P = [
      3.81216   5.30314  2.39676  0.15000   3.14159   % Wall_81
      1.25000   5.26876  2.75000  0.15000   3.14159   % Wall_82
     -0.05599   5.27499  0.16199  0.15000   3.14159   % Wall_83
     -2.55599   5.27500  4.83801  0.15000   3.14159   % Wall_83
     -6.20000   5.27500  2.75000  0.15000   3.14159   % Wall_84
     -7.50000   4.24694  2.20612  0.15000  -1.57080   % Wall_85
     -7.50000   1.99694  2.29388  0.15000  -1.57080   % Wall_85
     -7.50000  -1.78462  4.43076  0.15000  -1.57080   % Wall_86
     -7.49999   0.71538  0.56924  0.15000  -1.57080   % Wall_86
     -6.32500  -5.37198  2.50000  0.15000   0.00000   % Wall_87
     -5.15151  -3.46280  3.59711  0.15000   1.57080   % Wall_88
      0.38377  -3.31355  1.84109  0.15000  -1.57962   % Wall_88_clone
     -5.17186   2.66687  3.59711  0.15000   1.57080   % Wall_88_clone_0
     -2.33044  -4.44821  1.88111  0.15000  -1.57962   % Wall_88_clone_clone_0_clone
     -1.15582   0.64324  4.17126  0.15000  -3.12845   % Wall_88_clone_clone_0_clone_0
     -1.16525  -0.80438  4.17126  0.15000  -3.12845   % Wall_88_clone_clone_0_clone_0_clone
      3.18351  -0.26685  1.59910  0.15000  -3.12845   % Wall_88_clone_clone_0_clone_1
     -6.62669   0.86055  1.59910  0.15000  -3.12845   % Wall_88_clone_clone_0_clone_1_clone
     -7.47137  -4.59550  1.34006  0.15000  -1.57962   % Wall_88_clone_clone_0_clone_clone
     -0.00246   3.69368  3.12824  0.15000  -1.57962   % Wall_88_clone_clone_1
      2.27024   2.40147  2.83827  0.15000  -1.57962   % Wall_88_clone_clone_1_clone
      2.13924  -2.58302  3.04334  0.15000  -1.57080   % Wall_93
     -0.11991  -5.38792 10.10330  0.15000   0.00000   % Wall_94
      4.99029   0.48667  1.50348  0.15000   1.57080   % Wall_96
      4.99028   3.23667  3.99652  0.15000   1.57080   % Wall_96
      5.01671  -1.95457  3.99652  0.15000   1.57080   % Wall_96_clone
      5.01672  -4.70457  1.50348  0.15000   1.57080   % Wall_96_clone
     -6.54397   5.19986  0.90000  0.01000   0.00000   % bookshelf
     -6.09397   4.99986  0.02000  0.40000   0.00000   % bookshelf
     -6.99397   4.99986  0.02000  0.40000   0.00000   % bookshelf
      3.45192   5.21125  0.90000  0.01000   0.00000   % bookshelf_1
      3.90192   5.01125  0.02000  0.40000   0.00000   % bookshelf_1
      3.00192   5.01125  0.02000  0.40000   0.00000   % bookshelf_1
     -4.48379  -4.68413  0.02000  0.45000   0.00000   % cabinet
     -4.71879  -4.44913  0.45000  0.02000   0.00000   % cabinet
     -4.71879  -4.91913  0.45000  0.02000   0.00000   % cabinet
     -5.23789  -2.06545  0.02000  0.45000   0.00000   % cabinet_0
     -5.47289  -1.83045  0.45000  0.02000   0.00000   % cabinet_0
     -5.47289  -2.30045  0.45000  0.02000   0.00000   % cabinet_0
     -5.17896  -0.61193  0.02000  0.45000  -1.57080   % cabinet_1
     -4.94396  -0.37693  0.45000  0.02000  -1.57080   % cabinet_1
     -5.41396  -0.37693  0.45000  0.02000  -1.57080   % cabinet_1
];
% koła: [x y promień]; promień kosza wyliczony z momentu bezwładności
% izz = m r^2 / 2 (m = 4,83076 kg, izz = 0,126223 kg m^2)
K = [
     -1.97728   2.80376  0.020   % noga stołu
     -1.97728   2.04376  0.020   % noga stołu
     -3.33728   2.04376  0.020   % noga stołu
     -3.33728   2.80376  0.020   % noga stołu
      4.01857  -3.22295  0.020   % noga stołu
      3.25858  -3.22725  0.020   % noga stołu
      3.25087  -1.86727  0.020   % noga stołu
      4.01086  -1.86297  0.020   % noga stołu
     -0.38079   4.89439  0.229   % kosz first_2015_trash_can_0
];

% wolna przestrzeń świata: komórki wnętrza (x od -7,4 do 4,9 m, y od -5,3 do 5,2 m)
% odległe od przeszkód o więcej niż 0,1 m
osie = ((1:200) - 100) / 10;
[X, Y] = meshgrid(osie, osie);
wnetrze = X > -7.4 & X < 4.9 & Y > -5.3 & Y < 5.2;
wnetrze(wnetrze) = odleglosc([X(wnetrze) Y(wnetrze)], P, K) > 0.1;

pliki = dir("test_eksploracja_*.mat");
T = table();
for i = 1:numel(pliki)
    s = load(pliki(i).name); w = s.wynik;
    [iy, ix] = find(w.mapa == 1);
    komorki = [(ix - 100) / 10, (iy - 100) / 10];     % środki zajętych komórek [m]
    d = odleglosc(komorki, P, K);                     % odległość od najbliższej przeszkody świata
    ds = sort(d);
    dr = odleglosc(w.trajektoria(:, 1:2), P, K);      % odległość środka robota od przeszkód
    blisko = dr < POL_SZEROKOSCI;
    zblizenia = sum(diff([0; blisko]) == 1);          % liczba odcinków jazdy bliżej niż połowa szerokości
    pokrycie = 100 * mean(w.mapa(wnetrze) == 0);      % część wolnej przestrzeni świata wolna na mapie [%]
    wiersz = table(string(pliki(i).name), w.sila_wirowa, numel(d), median(d), ...
        ds(ceil(0.9 * numel(ds))), 100 * mean(d <= 0.1), max(d), min(dr), zblizenia, pokrycie, ...
        'VariableNames', ["plik" "sila_wirowa" "komorki_zajete" "blad_mediana_m" ...
        "blad_p90_m" "proc_do_0_1m" "blad_max_m" "odstep_min_m" "zblizenia" "pokrycie_proc"]);
    T = [T; wiersz]; %#ok<AGROW>

    figure;
    imagesc(osie, osie, double(w.mapa), [-1 1]);
    set(gca, 'YDir', 'normal'); axis equal;
    colormap([0.7 0.7 0.7; 1 1 1; 0 0 0]);
    hold on;
    for j = 1:size(P, 1)
        c = cos(P(j,5)); sn = sin(P(j,5));
        r = [-1 -1; 1 -1; 1 1; -1 1; -1 -1] .* (P(j,3:4) / 2);
        plot(P(j,1) + c*r(:,1) - sn*r(:,2), P(j,2) + sn*r(:,1) + c*r(:,2), 'r-', 'LineWidth', 1);
    end
    a = linspace(0, 2*pi, 30)';
    for j = 1:size(K, 1)
        plot(K(j,1) + K(j,3)*cos(a), K(j,2) + K(j,3)*sin(a), 'r-', 'LineWidth', 1);
    end
    plot(w.trajektoria(:,1), w.trajektoria(:,2), 'b-');
    xlim([-8.5 6]); ylim([-6.5 6.5]);
    xlabel('x [m]'); ylabel('y [m]');
    title(sprintf("Mapa (czarne komórki) i przeszkody świata (czerwone), siła wirowa %g", w.sila_wirowa));
    hold off;
    [~, nazwa] = fileparts(pliki(i).name);
    exportgraphics(gcf, "porownanie_" + nazwa + ".png");
end
disp(T);
end

function d = odleglosc(p, P, K)
% najmniejsza odległość punktów p (N x 2) od prostokątów P i kół K; 0 wewnątrz
d = inf(size(p, 1), 1);
for j = 1:size(P, 1)
    c = cos(P(j,5)); s = sin(P(j,5));
    dx = p(:,1) - P(j,1); dy = p(:,2) - P(j,2);
    u = abs( c*dx + s*dy) - P(j,3)/2;
    v = abs(-s*dx + c*dy) - P(j,4)/2;
    d = min(d, hypot(max(u, 0), max(v, 0)));
end
for j = 1:size(K, 1)
    d = min(d, max(hypot(p(:,1) - K(j,1), p(:,2) - K(j,2)) - K(j,3), 0));
end
end
