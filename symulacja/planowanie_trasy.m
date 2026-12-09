clear;
%% Wczytanie Mapy
image = imread(['labirynt.png']);
grayimage = rgb2gray(image);
% Jeśli ściany są czarne, a tło białe, używamy < (mniejsze niż)
bw = grayimage < 200; 

% Tworzymy mapę:
map = binaryOccupancyMap(bw, 20);

% Opcjonalnie: Inflacja
robotRadius = 0.2;
inflate(map, robotRadius);

%% 2. Pobieranie punktów
figure(1);
show(map);
title('Kliknij START (musi być w białym polu)');
hold on;

% START
disp('Kliknij START...');
pStartWorld = ginput(1); % Pobiera [x, y] w metrach
pStartGrid = world2grid(map, pStartWorld); % <-- TO NAPRAWIA BŁĄD (Metry -> Kratki)

% Rysujemy punkt startu
plot(pStartWorld(1), pStartWorld(2), 'go', 'LineWidth', 3, 'MarkerSize', 10);

% CEL
disp('Kliknij CEL...');
title('Kliknij CEL (musi być w białym polu)');
pEndWorld = ginput(1); % Pobiera [x, y] w metrach
pEndGrid = world2grid(map, pEndWorld); % <-- TO NAPRAWIA BŁĄD (Metry -> Kratki)

% Rysujemy punkt celu
plot(pEndWorld(1), pEndWorld(2), 'rx', 'LineWidth', 3, 'MarkerSize', 10);

%% 3. Planowanie Trasy
planner = plannerAStarGrid(map);

% Sprawdzamy czy punkty są wolne w świecie siatki
if checkOccupancy(map, pStartWorld) == 1 || checkOccupancy(map, pEndWorld) == 1
    errordlg('Kliknąłeś w ścianę! Uruchom skrypt ponownie i celuj w białe.', 'Błąd');
    error('Punkt zajęty');
end

% Planujemy trasę używając współrzędnych KRATKOWYCH (Grid)
[pathGrid, solutionInfo] = plan(planner, pStartGrid, pEndGrid);

% %% 4. Konwersja wyniku i Rysowanie
% if isempty(pathGrid)
%     disp('Nie znaleziono trasy!');
% else
%     % Algorytm zwraca trasę w kratkach. Musimy to zamienić z powrotem na metry, żeby narysować.
%     pathWorld = grid2world(map, pathGrid); 
% 
%     % Rysujemy
%     plot(pathWorld(:,1), pathWorld(:,2), 'r-', 'LineWidth', 3);
%     legend('Mapa', 'Start', 'Cel', 'Trasa A*');
%     title('Sukces! Trasa wyznaczona');
% end
% hold off;

%% 4. Konwersja wyniku, SZYBKIE Wygładzanie LoS i Bazowanie
if isempty(pathGrid)
    errordlg('Nie znaleziono trasy! Zmniejsz robotRadius (inflację) lub upewnij się, że cel jest osiągalny.', 'Błąd A*');
    disp('Nie znaleziono trasy!');
else
    disp('Trasa A* znaleziona! Rozpoczynam wygładzanie...');
    tic; % Startujemy stoper, żeby zobaczyć jak szybko to policzy
    
    % Zamiana na metry (Oryginalna, poszarpana trasa A*)
    pathWorld = grid2world(map, pathGrid); 
    
    % SZYBKI ALGORYTM LINE-OF-SIGHT (Wersja "Forward")
    smoothPath = pathWorld(1,:); 
    curr_idx = 1;
    res = map.Resolution;
    
    while curr_idx < size(pathWorld, 1)
        last_safe_idx = curr_idx + 1; % Zawsze możemy dojechać do sąsiada z A*
        
        % Patrzymy w przód, dopóki nie uderzymy w ścianę
        for test_idx = curr_idx + 2 : size(pathWorld, 1)
            p1 = pathWorld(curr_idx,:);
            p2 = pathWorld(test_idx,:);
            
            dist = norm(p2 - p1);
            num_samples = max(ceil(dist * res * 2), 5); 
            
            % Interpolacja
            test_pts = [linspace(p1(1), p2(1), num_samples)', linspace(p1(2), p2(2), num_samples)'];
            
            % Sprawdzamy kolizję
            isCollision = any(checkOccupancy(map, test_pts) == 1);
            
            if isCollision
                break; % Uderzyliśmy w ścianę! Przerywamy sprawdzanie dalej.
            else
                last_safe_idx = test_idx; % Zapisujemy, że ten punkt był jeszcze widoczny
            end
        end
        
        % Dodajemy najdalszy bezpieczny punkt do wygładzonej trasy
        smoothPath = [smoothPath; pathWorld(last_safe_idx,:)];
        curr_idx = last_safe_idx; % Przeskakujemy tam i szukamy dalej
    end
    
    czas_los = toc;
    disp(['Wygładzanie zakończone w ', num2str(czas_los), ' sekund!']);
    
    % Rysowanie
    plot(pathWorld(:,1), pathWorld(:,2), 'r--', 'LineWidth', 1.5);
    plot(smoothPath(:,1), smoothPath(:,2), 'b-', 'LineWidth', 3);
    plot(smoothPath(:,1), smoothPath(:,2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b');
    legend('Mapa', 'Start', 'Cel', 'Surowy A*', 'Wygładzony LoS', 'Węzły LoS', 'Location', 'bestoutside');
    title('Labirynt: Szybki A* + LoS');
    
    % BAZOWANIE TRASY (Translacja do [0,0])
    punkt_startowy = smoothPath(1,:);
    pathForRobot = smoothPath - punkt_startowy;
    assignin('base', 'pathForRobot', pathForRobot);
    assignin('base', 'punkt_startowy', punkt_startowy); % Konieczne do późniejszego odbazowania!
    disp('Zbazowana i wygładzona trasa gotowa dla Simulinka.');
end
hold off;