%% Simulaciones del monoplaza FSD
% Copia en .m de Simulaciones.mlx (para leer el código en GitHub).
% Carga el coche de Coche.m (misma carpeta) y lo pone a competir en las pruebas UMA-FSD.

%% 0 · Cargar el coche
coche = Coche();                     % mi monoplaza: Coche.m (en la misma carpeta)
p    = coche.p;
ctrl = coche.ctrl;

% Los tres coches que compiten: la referencia de las prácticas y los míos
modelos = {@pasoDinamico, coche.modelo4R, coche.modeloTV};
nombres = {'Bici (P2)', '4 ruedas', '4 ruedas + TV'};
colores = {[0.45 0.47 0.50], [0.48 0.36 0.90], [1.00 0.42 0.21]};
nM = numel(modelos);

%% 1 · E1 · Aceleración (P1)
p.x_meta = 75;     % línea de cronometraje [m]
p.x_box  = 100;    % final de la caja de frenada [m]
dt1 = 0.005;  Tmax1 = 20;
z0 = [0; 0; 0; 0; 0; 0];

E1 = cell(1,nM);  tE1 = zeros(1,nM);
fprintf('E1 · Aceleración (cruza %d m) · caja_cuenta = %d\n', p.x_meta, ctrl.caja_cuenta);
for i = 1:nM
    [E1{i}, tE1(i)] = simularE1(z0, p, ctrl, dt1, Tmax1, modelos{i}, coche);
    fprintf('   %-14s  t = %.3f s   se detiene en X = %.1f m\n', nombres{i}, tE1(i), E1{i}.X(end));
end

fig = figure('Name','E1 · Aceleración', 'Color','w');  try, theme(fig,'light'); catch, end
hold on;  grid on;
for i = 1:nM
    plot(E1{i}.X, E1{i}.vx, '-', 'Color', colores{i}, 'LineWidth', 2);
end
plot([p.x_meta p.x_meta], [0 40], 'k--');  plot([p.x_box p.x_box], [0 40], 'r--');
text(p.x_meta, 38, ' meta', 'Color','k');  text(p.x_box, 38, ' fin de la caja', 'Color','r');
xlabel('posición X [m]');  ylabel('velocidad [m/s]');  ylim([0 40]);
legend(nombres, 'Location','northwest');
title('E1 · Aceleración y frenada');

%% 1b · E1 · Animación desde arriba
% La aceleración vista desde arriba: cada coche en su carril, con las luces de freno y el
% punto donde empieza a frenar. Necesita la sección 1.
% Argumentos: cada (pasos que se saltan) · archivo ('' / 'E1.gif' / 'E1.mp4') · lento (1 = tiempo real)
animarE1(E1, nombres, colores, p, 4, '', 2);

%% 2 · E2 · Skidpad en 8 (P2 + P4)
geom.R_in  = 15.25/2;                    % radio interior (conos azules) [m]
geom.R_out = geom.R_in + 3;              % radio exterior (conos amarillos) [m]
geom.R     = (geom.R_in + geom.R_out)/2; % línea central [m]
dt2 = 0.002;

pista = generarSkidpad(geom, 0.25);                  % camino del 8 (puntos cada 25 cm)
ctrl.v_skid = coche.planificar(geom.R, ctrl, p);     % el coche decide su velocidad

E2 = cell(1,nM);
fprintf('E2 · Skidpad en 8 a %.1f m/s (k = %.2f)\n', ctrl.v_skid, ctrl.k_agres);
for i = 1:nM
    E2{i} = simularE2(p, ctrl, geom, pista, dt2, modelos{i}, coche);
    if E2{i}.fueraCarril, aviso = '   (¡sale del carril!)'; else, aviso = ''; end
    fprintf('   %-14s  dcha %.3f s · izda %.3f s · TIEMPO = %.3f s%s\n', nombres{i}, ...
        E2{i}.tDcha, E2{i}.tIzda, E2{i}.tFinal, aviso);
end

fig = figure('Name','E2 · Skidpad en 8', 'Color','w', 'Position',[60 60 1300 430]);
try, theme(fig,'light'); catch, end
for i = 1:nM
    ax = subplot(1, nM, i);
    dibujarSkidpad(ax, geom, pista);
    plot(ax, E2{i}.X, E2{i}.Y, '-', 'Color', colores{i}, 'LineWidth', 1.6);
    f = E2{i}.fuera;
    plot(ax, E2{i}.X(f), E2{i}.Y(f), '.', 'Color', [0.85 0.10 0.10], 'MarkerSize', 8);
    title(ax, sprintf('%s · %.3f s', nombres{i}, E2{i}.tFinal));
end

%% 3 · E2 · Barrido de agresividad
kVals = 0.85:0.05:1.15;                      % agresividades que se prueban
T = nan(nM, numel(kVals));  F = false(nM, numel(kVals));
for j = 1:numel(kVals)
    ck = ctrl;  ck.k_agres = kVals(j);
    ck.v_skid = coche.planificar(geom.R, ck, p);
    for i = 1:nM
        h = simularE2(p, ck, geom, pista, dt2, modelos{i}, coche);
        T(i,j) = h.tFinal;  F(i,j) = h.fueraCarril;
    end
end

% Tabla en la consola
fprintf('\nBarrido del skidpad (X = se sale del carril)\n   k     v[m/s]');
fprintf('  %15s', nombres{:});  fprintf('\n');
for j = 1:numel(kVals)
    fprintf('  %.2f   %5.2f ', kVals(j), sqrt(kVals(j)*min(p.mu_d,p.mu_t)*p.g*geom.R));
    for i = 1:nM
        if F(i,j), m = 'X'; else, m = ' '; end
        fprintf('     %8.3f s %s', T(i,j), m);
    end
    fprintf('\n');
end

% Gráfica: punto relleno = dentro, aspa = fuera
fig = figure('Name','E2 · Barrido de agresividad', 'Color','w');  try, theme(fig,'light'); catch, end
hold on;  grid on;  hL = gobjects(1,nM);
for i = 1:nM
    hL(i) = plot(kVals, T(i,:), '-', 'Color', colores{i}, 'LineWidth', 1.8);
    ok = ~F(i,:);
    plot(kVals(ok),  T(i,ok),  'o', 'MarkerFaceColor', colores{i}, 'MarkerEdgeColor','w', 'MarkerSize', 8);
    plot(kVals(~ok), T(i,~ok), 'x', 'Color', colores{i}, 'MarkerSize', 11, 'LineWidth', 2);
end
xlabel('agresividad k');  ylabel('tiempo del skidpad [s]');
legend(hL, nombres, 'Location','northeast');
title('Skidpad en 8 · ● dentro del carril   ✕ se sale');

%% 4 · E2 · Animación
% Un panel por coche. Argumentos: cada (pasos que se saltan, más = más rápido)
% · archivo ('' / 'E2.gif' / 'E2.mp4') · lento (1 = tiempo real, 2 = la mitad de rápido)
animarSkidpad(geom, pista, E2, nombres, colores, 40, '', 1);

%% 5 · E3 · Autocross + Trackdrive (P4)
ancho    = 3.0;      % ancho del carril [m]
nVueltas = 10;       % Trackdrive: 10 vueltas (la 1.ª es el Autocross)
pen      = 2;        % penalización supuesta por cada salida de pista [s]
dt3      = 0.002;

[centro, cono_izq, cono_der] = generarCircuito(ancho);    % lo que nos daría el profe
fprintf('E3 · Circuito de %.0f m · %d vueltas (puede tardar un poco)\n', ...
    sum(hypot(diff(centro([1:end 1],1)), diff(centro([1:end 1],2)))), nVueltas);

E3 = cell(1,nM);
for i = 1:nM
    E3{i} = simularE3(p, ctrl, centro, ancho, nVueltas, dt3, modelos{i}, coche);
    h = E3{i};
    fprintf('   %-14s  Autocross %6.2f s · Trackdrive %7.2f s · salidas %d · error máx %.2f m\n', ...
        nombres{i}, h.tAutocross + pen*(h.salidas > 0), h.tTrackdrive + pen*h.salidas, h.salidas, h.errMax);
end

% --- Figura 1: el circuito y la trayectoria del TV coloreada por velocidad ---
fig = figure('Name','E3 · Autocross + Trackdrive', 'Color','w', 'Position',[60 60 1300 480]);
try, theme(fig,'light'); catch, end
ax = subplot(1,2,1);
dibujarCircuito(ax, centro, cono_izq, cono_der);
h = E3{3};
scatter(ax, h.X, h.Y, 6, h.vx*3.6, 'filled');  cb = colorbar(ax);  ylabel(cb, 'velocidad [km/h]');
plot(ax, centro(1,1), centro(1,2), 'ks', 'MarkerSize',10, 'MarkerFaceColor','k');
title(ax, sprintf('%s · trayectoria coloreada por velocidad', nombres{3}));
xlabel(ax,'X [m]');  ylabel(ax,'Y [m]');

% --- Figura 2: perfil de velocidad planificado y lo que hace el coche en la 1.ª vuelta ---
ax2 = subplot(1,2,2);  hold(ax2,'on');  grid(ax2,'on');
sP = [0; cumsum(h.plan.ds(1:end-1))];
plot(ax2, sP, h.plan.v*3.6, 'k--', 'LineWidth', 1.5);
for i = 1:nM
    h = E3{i};  v1 = h.t <= h.tAutocross;                       % solo la 1.ª vuelta
    plot(ax2, sP(h.s(v1)), h.vx(v1)*3.6, '-', 'Color', colores{i}, 'LineWidth', 1.4);
end
xlabel(ax2, 'distancia desde la salida [m]');  ylabel(ax2, 'velocidad [km/h]');
legend(ax2, ['planificada', nombres], 'Location','southoutside', 'Orientation','horizontal');
title(ax2, 'Perfil de velocidad (planificación) y vuelta de Autocross');

%% 5b · E3 · Animación de la carrera
% vueltasAnim = cuántas vueltas se ven;  cada = fotogramas que se saltan (más alto = más rápido)
% archivo ('' / 'E3.gif' / 'E3.mp4') · lento (1 = tiempo real, 2 = la mitad de rápido)
animarE3(centro, cono_izq, cono_der, E3, nombres, colores, coche, 2, 2, '', 1);

%% 5c · E3 · Carrera entre distintos Kr (vectorización de par)
% Mismo coche y mismo plan en el circuito del E3; solo cambia la ganancia Kr del TV.
% Kr = 0 es el coche sin vectorización (el 4 ruedas).
Krs       = [0 500 1000 2000 5000 7500 10000 15000 20000 30000 40000 50000 80000];
vueltasKr = 2;
nK = numel(Krs);
colKr = cell(1, nK);  colKr{1} = [0.55 0.58 0.65];              % sin TV en gris
deg = [linspace(0.15,1.00,nK-1)' linspace(0.70,0.42,nK-1)' linspace(0.90,0.21,nK-1)'];
for j = 2:nK, colKr{j} = deg(j-1,:); end                         % de cian (Kr bajo) a naranja (Kr alto)
EKr = cell(1, nK);  nomKr = cell(1, nK);  tKr = zeros(1, nK);
for j = 1:nK
    pj = p;  pj.Kr = Krs(j);
    EKr{j} = simularE3(pj, ctrl, centro, ancho, vueltasKr, dt3, coche.modeloTV, coche);
    nomKr{j} = sprintf('Kr = %d', Krs(j));
    tV = EKr{j}.tVuelta(1:vueltasKr);  tKr(j) = sum(tV(~isnan(tV)));
    fprintf('   %-10s  %d vueltas en %6.2f s · salidas %d · error máx %.2f m\n', ...
        nomKr{j}, vueltasKr, tKr(j), EKr{j}.salidas, EKr{j}.errMax);
end
nomKr{1} = 'Sin TV (Kr = 0)';

% --- Tiempo de la carrera frente a Kr ---
fig = figure('Name','E3 · Tiempo frente a Kr', 'Color','w', 'Position',[80 80 760 420]);
try, theme(fig,'light'); catch, end
conTV = Krs > 0;  [tMin, iMin] = min(tKr);
semilogx(Krs(conTV), tKr(conTV), 'o-', 'Color', [1.00 0.42 0.21], 'LineWidth', 1.8, 'MarkerFaceColor', [1.00 0.42 0.21]);
hold on;  grid on;
plot(Krs(iMin), tMin, 'p', 'MarkerSize', 16, 'MarkerFaceColor', [0.10 0.55 0.30], 'MarkerEdgeColor', 'k');
xlabel('K_r [N·m/(rad/s)]');  ylabel(sprintf('tiempo de %d vueltas [s]', vueltasKr));
title(sprintf('Mejor: K_r = %d (%.2f s) · sin TV: %.2f s y %d salidas', Krs(iMin), tMin, tKr(1), EKr{1}.salidas));

% --- Animación de la carrera con unos pocos (con todos no se ve nada) ---
% Marcador con el Mz de cada coche y el instante exacto en que cruza la meta.
% Último argumento: nombre de un .gif para guardarla (por ejemplo 'carrera_kr.gif'); '' = no se guarda.
ver = ismember(Krs, [0 500 5000 50000]);
animarKr(centro, cono_izq, cono_der, EKr(ver), nomKr(ver), colKr(ver), Krs(ver), coche, vueltasKr, 4, '');

%% 5d · E3 · Momento pedido por el TV en una vuelta
% Una vuelta del coche con TV (el de la sección 5, con el Kr de Coche.m) y el momento Mz que pide.
% Último argumento: '' = solo se ve;  'mz_vuelta.gif' = guarda un gif;  'mz_vuelta.mp4' = guarda un vídeo.
animarMz(centro, cono_izq, cono_der, E3{3}, coche, 1, 3, '');

%% 5e · Subviraje: neutro, subvirador y con TV en la misma curva
% Lo mismo que la diapositiva del coche subvirador, pero simulado con mi modelo de 4 ruedas:
% tres coches en la misma curva, con el MISMO volante (Ackermann para R) y la MISMA velocidad.
%   neutro (misma rigidez y agarre delante y detrás) · el nuestro (subvirador) · el nuestro con TV
% Argumentos: velocidad [m/s], radio [m], duración [s], fotogramas que se saltan, '' / 'subviraje.gif' / 'subviraje.mp4'
demoSubviraje(coche, 12, 20, 5, 10, '');

%% 5f · E3 · Círculos de fricción de cada rueda en una vuelta
% Una vuelta del coche con TV y el círculo de fricción de cada rueda (mu·Fz), que crece y encoge
% con el peso que le cae a cada rueda al acelerar, frenar y girar.
% Necesita la sección 5 (circuito y E3). Último argumento: '' / 'circulos.gif' / 'circulos.mp4'
animarCirculos(centro, cono_izq, cono_der, E3{3}, coche, 1, 3, '');

%% 5g · Vuelta al Nürburgring en 3D
% Una vuelta al Nürburgring GP (trazado real, ~5,1 km) con el coche con TV y el de 4 ruedas sin TV.
% El archivo Nuerburgring.csv tiene que estar en la misma carpeta que Simulaciones.
[cN, bI, bD, anchoN] = generarNurburgring('Nuerburgring.csv', 1);   % línea central cada 1 m
ctrlN = ctrl;  ctrlN.v_cru = 30;        % velocidad máxima 108 km/h, como lo que alcanza en el E3
cochesN = [3 2];                        % 4 ruedas + TV y 4 ruedas
NUR = cell(1, numel(cochesN));
fprintf('Nürburgring GP · %.2f km\n', size(cN,1)/1000);
for j = 1:numel(cochesN)
    i = cochesN(j);
    NUR{j} = simularE3(p, ctrlN, cN, anchoN, 1, 0.002, modelos{i}, coche);
    fprintf('   %-14s  vuelta %6.2f s · salidas %d · error lateral máx %.2f m\n', ...
        nombres{i}, NUR{j}.tVuelta(1), NUR{j}.salidas, NUR{j}.errMax);
end

% Animación en 3D. Argumentos: coche que sigue la cámara (1 = el de TV) · cada · archivo
% ('' / 'nurburgring.mp4') · lento (1 = tiempo real) · vista ('persecucion' / 'cenital')
% · tramo [t0 t1] en segundos ([] = la vuelta entera, ~3 min)
animar3D(cN, bI, bD, NUR, nombres(cochesN), colores(cochesN), coche, 1, 1, '', 1, 'persecucion', [0 60]);

%% 6 · E4a · ACC, seguimiento del líder (P3)
esc.lead_X0 = 30;   % posición inicial del líder [m]
esc.Tmax    = 22;   % duración [s]
z0 = [0; 0; 0; 0; 0; 0];

E4 = cell(1,nM);
for i = 1:nM, E4{i} = simularE4(z0, p, esc, p.dt, modelos{i}, coche); end

fprintf('E4 · ACC (seguimiento del líder)\n');
for i = 1:nM
    fprintf('   %-14s  separación mínima = %.2f m\n', nombres{i}, min(E4{i}.gap));
end

fig = figure('Name','E4 · ACC', 'Color','w');  try, theme(fig,'light'); catch, end
subplot(2,1,1);  hold on;  grid on;
plot(E4{3}.t, E4{3}.vl, 'k--', 'LineWidth', 1.5);
for i = 1:nM, plot(E4{i}.t, E4{i}.vx, '-', 'Color', colores{i}, 'LineWidth', 1.6); end
ylabel('velocidad [m/s]');  legend(['líder', nombres], 'Location','southeast');  title('E4 · ACC');
subplot(2,1,2);  hold on;  grid on;
plot(E4{3}.t, E4{3}.d_des, 'k--', 'LineWidth', 1.5);
for i = 1:nM, plot(E4{i}.t, E4{i}.gap, '-', 'Color', colores{i}, 'LineWidth', 1.6); end
xlabel('t [s]');  ylabel('separación [m]');  legend(['deseada', nombres], 'Location','southeast');

%% 7 · E4b · Parada de emergencia con sensores reales (P5)
[centroP5, cono_izq5, cono_der5] = generarPista(3.0);       % pista de la P4/P5 (la del profe)
io = round(size(centroP5,1)*0.35);                           % obstáculo a ~1/3 de vuelta (como en la P5)
obst.X = centroP5(io,1);  obst.Y = centroP5(io,2);
tipos = {'bici', '4R', 'TV'};

E4b = cell(1,nM);
fprintf('E4b · Parada de emergencia (sensores + EKF + TTC)\n');
for i = 1:nM
    rng(1);                                                  % mismo ruido para los tres
    E4b{i} = simularE4b(p, ctrl, centroP5, obst, p.dt, tipos{i}, coche);
    h = E4b{i};  e = hypot(h.X - h.Xh, h.Y - h.Yh);
    if min(h.d_obs) > 1.5, res = 'para a tiempo'; else, res = '¡CHOCA!'; end
    fprintf('   %-14s  error del EKF %.2f m (máx %.2f) · se para a %.1f m del obstáculo (%s)\n', ...
        nombres{i}, mean(e), max(e), min(h.d_obs), res);
end

% El TV sin filtro, para ver qué hace el ruido de los sensores
pSin = p;  pSin.tau_tv = 0;  rng(1);
hSin = simularE4b(pSin, ctrl, centroP5, obst, p.dt, 'TV', coche);
fprintf('   TV · cambio medio de Mz cada 2 ms: sin filtro %.0f N·m · con filtro %.0f N·m\n', ...
    mean(abs(diff(hSin.Mz))), mean(abs(diff(E4b{3}.Mz))));

% --- Figura ---
fig = figure('Name','E4b · Parada de emergencia', 'Color','w', 'Position',[60 60 1300 520]);
try, theme(fig,'light'); catch, end
ax = subplot(2,2,[1 3]);
dibujarCircuito(ax, centroP5, cono_izq5, cono_der5);
h = E4b{3};
hR = plot(ax, h.X,  h.Y,  'k-',  'LineWidth', 1.6);
hE = plot(ax, h.Xh, h.Yh, 'm--', 'LineWidth', 1.1);
hO = plot(ax, obst.X, obst.Y, 'rx', 'MarkerSize', 16, 'LineWidth', 3);
legend(ax, [hR hE hO], {'real', 'estimada (EKF)', 'obstáculo'}, 'Location','southoutside', 'Orientation','horizontal');
title(ax, sprintf('%s: lo que pasa y lo que cree el coche', nombres{3}));

ax2 = subplot(2,2,2);  hold(ax2,'on');  grid(ax2,'on');
for i = 1:nM, plot(ax2, E4b{i}.t, E4b{i}.vx*3.6, '-', 'Color', colores{i}, 'LineWidth', 1.6); end
k0 = find(E4b{3}.stop, 1);
if ~isempty(k0), plot(ax2, E4b{3}.t(k0)*[1 1], ylim(ax2), 'r--'); end
ylabel(ax2, 'velocidad [km/h]');  legend(ax2, nombres, 'Location','northeast');
title(ax2, 'Velocidad (línea roja = salta el TTC)');

ax3 = subplot(2,2,4);  hold(ax3,'on');  grid(ax3,'on');
plot(ax3, hSin.t, hSin.Mz, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 0.8);
plot(ax3, E4b{3}.t, E4b{3}.Mz, '-', 'Color', colores{3}, 'LineWidth', 1.6);
xlabel(ax3, 't [s]');  ylabel(ax3, 'M_z [N·m]');  legend(ax3, {'sin filtro', 'con filtro'}, 'Location','southoutside', 'Orientation','horizontal');
title(ax3, 'Momento del TV con sensores reales');

%% Funciones de las pruebas

function z_next = pasoDinamico(z, u, p, dt)
% PASODINAMICO  Bicicleta dinámica de la P2 (referencia: no modificar).
    Fx = u(1);  delta = u(2);
    X = z(1); Y = z(2); psi = z(3);
    vx = z(4); vy = z(5); r = z(6);
    L = p.ld + p.lt;
    vx_c = max(vx, 1.0);                          % evita dividir por 0

    % Ángulos de deriva y fuerzas laterales (neumático lineal)
    alpha_d = delta - (vy + p.ld*r)/vx_c;
    alpha_t =       - (vy - p.lt*r)/vx_c;
    Fyd = p.Cad*alpha_d;
    Fyt = p.Cat*alpha_t;

    % Límites de adherencia por eje
    Fzd = p.m*p.g*p.lt/L;
    Fzt = p.m*p.g*p.ld/L;
    Fyd = max(min(Fyd, p.mu_d*Fzd), -p.mu_d*Fzd);
    Fyt = max(min(Fyt, p.mu_t*Fzt), -p.mu_t*Fzt);
    Fx_max = p.mu_d*Fzd + p.mu_t*Fzt;
    Fx = max(min(Fx, Fx_max), -Fx_max);

    % Resistencias (P1)
    Ra = 0.5*p.rho*p.Cd*p.Af*vx^2;
    Rr = p.fr*p.m*p.g*cos(p.theta);
    Rg = p.m*p.g*sin(p.theta);

    % Ecuaciones del movimiento
    ax = (Fx - Ra - sign(vx)*Rr - Rg)/p.m + vy*r;
    ay = (Fyd + Fyt)/p.m - vx*r;
    dr = (p.ld*Fyd - p.lt*Fyt)/p.Iz;

    % Integración (Euler)
    vx_next  = max(vx + ax*dt, 0);
    vy_next  = vy + ay*dt;
    r_next   = r + dr*dt;
    X_next   = X + (vx*cos(psi) - vy*sin(psi))*dt;
    Y_next   = Y + (vx*sin(psi) + vy*cos(psi))*dt;
    psi_next = psi + r*dt;
    z_next = [X_next; Y_next; psi_next; vx_next; vy_next; r_next];
end

function [hist, t_evento] = simularE1(z0, p, ctrl, dt, Tmax, modelo, coche)
% SIMULARE1  Aceleración 75 m + frenada en la caja (P1).
%   ctrl.caja_cuenta = true:  frena en el último momento para parar dentro de la caja
%   ctrl.caja_cuenta = false: frena al cruzar la meta (solo cuenta el tiempo)
    N = round(Tmax/dt);  z = z0;
    hist.t = zeros(1,N); hist.X = zeros(1,N); hist.vx = zeros(1,N);
    hist.Fx = zeros(1,N); hist.vr = zeros(1,N);
    e_int = 0;  cruzada = false;  t_evento = NaN;  k_fin = N;
    a_fren   = ((p.mu_d + p.mu_t)/2)*p.g;   % lo máximo que el agarre deja frenar [m/s^2]
    frenando = false;                        % todavía no hemos empezado a frenar

    for k = 1:N
        t = (k-1)*dt;
        % ¿Cuándo frenar? Depende del interruptor
        if ctrl.caja_cuenta
            d_fren = z(4)^2/(2*a_fren);                          % metros que necesito para parar
            if ~frenando && z(1) >= p.x_box - ctrl.margen - d_fren
                frenando = true;                                 % ya no cabe: frena
            end
        else
            if z(1) >= p.x_meta, frenando = true; end            % da igual la caja: frena en la meta
        end
        if frenando, v_ref = 0; else, v_ref = ctrl.v_cru; end

        [Fx, e_int] = coche.controlPI(v_ref, 0, z(4), e_int, dt, ctrl, p);
        z = modelo(z, [Fx; 0], p, dt);                           % recta: delta = 0
        hist.t(k) = t; hist.X(k) = z(1); hist.vx(k) = z(4); hist.Fx(k) = Fx; hist.vr(k) = v_ref;
        if ~cruzada && z(1) >= p.x_meta, cruzada = true; t_evento = t; end
        if cruzada && z(4) <= 0.05, k_fin = k; break; end
    end
    f = 1:k_fin;
    hist.t = hist.t(f); hist.X = hist.X(f); hist.vx = hist.vx(f);
    hist.Fx = hist.Fx(f); hist.vr = hist.vr(f);
end

function animarE1(E1, nombres, colores, p, cada, archivo, lento)
% ANIMARE1  La aceleración vista desde arriba: cada coche en su carril, la meta a 75 m y la
%   caja de frenada hasta 100 m. Las luces de freno se encienden cuando el coche frena y se
%   marca el punto donde empezó a frenar. Abajo, la velocidad frente a la posición.
%     cada    = pasos de la simulación que se saltan entre fotogramas (más = más rápido)
%     archivo = '' (no se guarda), 'algo.gif' o 'algo.mp4'
%     lento   = cámara lenta del vídeo (1 = tiempo real, 2 = la mitad de rápido...)
    if nargin < 6, archivo = ''; end
    if nargin < 7, lento = 1; end
    nC = numel(E1);
    tinta = [0.13 0.15 0.19];  gris = [0.45 0.48 0.53];  rojo = [0.86 0.12 0.15];
    fig = figure('Name','E1 · Aceleración desde arriba', 'Color','w', 'Position',[40 60 1400 660]);
    try, theme(fig,'light'); catch, end

    % ----- Pista vista desde arriba -----
    axP = axes('Parent', fig, 'Position', [0.09 0.55 0.88 0.38]);  hold(axP,'on');
    carril = 4;                                    % ancho de cada carril [m]
    yC = ((nC:-1:1) - (nC+1)/2)*carril;            % centro del carril de cada coche
    yA = nC*carril/2;  xFin = p.x_box + 12;
    patch(axP, 'Vertices', [-5 -yA; xFin -yA; xFin yA; -5 yA], 'Faces', 1:4, 'FaceColor', [0.93 0.94 0.96], 'EdgeColor', 'none');
    patch(axP, 'Vertices', [p.x_meta -yA; p.x_box -yA; p.x_box yA; p.x_meta yA], 'Faces', 1:4, ...
        'FaceColor', [1 0.92 0.89], 'EdgeColor', 'none');
    for c = 1:nC-1, plot(axP, [-5 xFin], [1 1]*(yC(c)+yC(c+1))/2, '--', 'Color', [0.78 0.80 0.84]); end
    plot(axP, [0 0], [-yA yA], '-', 'Color', tinta, 'LineWidth', 2);
    plot(axP, [p.x_meta p.x_meta], [-yA yA], '-', 'Color', tinta, 'LineWidth', 3);
    plot(axP, [p.x_box p.x_box], [-yA yA], '-', 'Color', rojo, 'LineWidth', 3);
    text(axP, 0, yA+1.6, 'salida', 'HorizontalAlignment','center', 'Color', tinta, 'FontSize', 11);
    text(axP, p.x_meta, yA+1.6, sprintf('meta · %d m', p.x_meta), 'HorizontalAlignment','center', 'Color', tinta, 'FontSize', 11, 'FontWeight','bold');
    text(axP, p.x_box, yA+1.6, sprintf('fin de la caja · %d m', p.x_box), 'HorizontalAlignment','center', 'Color', rojo, 'FontSize', 11, 'FontWeight','bold');
    text(axP, (p.x_meta+p.x_box)/2, -yA-1.6, 'caja de frenada', 'HorizontalAlignment','center', 'Color', rojo, 'FontSize', 11);
    axis(axP, 'equal');  xlim(axP, [-6 xFin]);  ylim(axP, [-yA-3 yA+3]);  axis(axP, 'off');
    hTit = title(axP, '', 'FontSize', 14, 'Color', tinta);

    largo = 3.0;  ancho = 1.4;                     % coche [m]
    cuerpo = [0 -ancho/2; largo*0.75 -ancho/2; largo 0; largo*0.75 ancho/2; 0 ancho/2];
    luz    = [0 -0.6; 0.35 -0.6; 0.35 0.6; 0 0.6];
    for c = 1:nC
        hEst(c)  = plot(axP, NaN, NaN, '-', 'Color', colores{c}, 'LineWidth', 3);
        hCoc(c)  = patch(axP, 'Vertices', cuerpo, 'Faces', 1:5, 'FaceColor', colores{c}, 'EdgeColor', tinta);
        hLuz(c)  = patch(axP, 'Vertices', luz, 'Faces', 1:4, 'FaceColor', [0.25 0.25 0.28], 'EdgeColor', 'none');
        hVel(c)  = text(axP, 0, yC(c)+1.6, '', 'FontSize', 10, 'Color', tinta, 'FontWeight', 'bold');
        hFre(c)  = plot(axP, NaN, NaN, 'v', 'MarkerSize', 9, 'MarkerFaceColor', rojo, 'MarkerEdgeColor', 'w');
        hFreT(c) = text(axP, NaN, NaN, '', 'FontSize', 9, 'Color', rojo, 'HorizontalAlignment', 'center');
        text(axP, -5.5, yC(c), nombres{c}, 'HorizontalAlignment', 'right', 'Color', colores{c}, 'FontWeight', 'bold', 'FontSize', 10);
    end

    % ----- Velocidad frente a posición -----
    axV = axes('Parent', fig, 'Position', [0.09 0.09 0.88 0.36]);  hold(axV,'on');  grid(axV,'on');
    vMax = max(cellfun(@(h) max(h.vx), E1))*3.6;
    patch(axV, 'Vertices', [p.x_meta 0; p.x_box 0; p.x_box vMax*1.15; p.x_meta vMax*1.15], 'Faces', 1:4, ...
        'FaceColor', [1 0.92 0.89], 'EdgeColor', 'none');
    plot(axV, [p.x_meta p.x_meta], [0 vMax*1.15], '-', 'Color', tinta, 'LineWidth', 1.5);
    plot(axV, [p.x_box p.x_box], [0 vMax*1.15], '-', 'Color', rojo, 'LineWidth', 1.5);
    for c = 1:nC
        hCur(c) = plot(axV, NaN, NaN, '-', 'Color', colores{c}, 'LineWidth', 2);
        hPun(c) = plot(axV, NaN, NaN, 'o', 'MarkerSize', 8, 'MarkerFaceColor', colores{c}, 'MarkerEdgeColor', 'w');
    end
    xlim(axV, [-6 xFin]);  ylim(axV, [0 vMax*1.15]);
    xlabel(axV, 'posición X [m]');  ylabel(axV, 'velocidad [km/h]');
    legend(axV, hCur, nombres, 'Location', 'northwest');

    % ----- Dónde empieza a frenar cada coche -----
    kFre = zeros(1,nC);  tMeta = nan(1,nC);
    for c = 1:nC
        h = E1{c};
        kf = find(h.vr == 0, 1);  if isempty(kf), kf = numel(h.t) + 1; end
        kFre(c) = kf;
        km = find(h.X >= p.x_meta, 1);  if ~isempty(km), tMeta(c) = h.t(km); end
    end

    % ----- Guardar (opcional) -----
    dtSim = E1{1}.t(2) - E1{1}.t(1);
    fps = 1/(cada*dtSim*lento);
    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4'), vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = fps;  open(vid); end

    % ----- Bucle -----
    nMax = max(cellfun(@(h) numel(h.t), E1));
    for k = unique([1:cada:nMax, nMax])
        for c = 1:nC
            h = E1{c};  kk = min(k, numel(h.t));
            x = h.X(kk);
            set(hCoc(c), 'Vertices', cuerpo + [x - largo, yC(c)]);
            set(hLuz(c), 'Vertices', luz + [x - largo - 0.1, yC(c)]);
            set(hEst(c), 'XData', h.X(1:kk), 'YData', yC(c)*ones(1,kk));
            frena = kk >= kFre(c);
            if frena, set(hLuz(c), 'FaceColor', rojo); else, set(hLuz(c), 'FaceColor', [0.25 0.25 0.28]); end
            if frena && h.vx(kk) > 0.1, est = '  FRENA'; elseif h.vx(kk) <= 0.1 && kk > 1, est = '  parado'; else, est = ''; end
            set(hVel(c), 'Position', [x - largo, yC(c)+1.6, 0], 'String', sprintf('%.0f km/h%s', h.vx(kk)*3.6, est));
            if frena && kFre(c) <= numel(h.t)
                xf = h.X(kFre(c));
                set(hFre(c), 'XData', xf, 'YData', yC(c) + carril/2 - 0.4);
                set(hFreT(c), 'Position', [xf, yC(c) - carril/2 + 0.5, 0], 'String', sprintf('frena a %.1f m', xf));
            end
            set(hCur(c), 'XData', h.X(1:kk), 'YData', h.vx(1:kk)*3.6);
            set(hPun(c), 'XData', x, 'YData', h.vx(kk)*3.6);
        end
        t = E1{1}.t(min(k, numel(E1{1}.t)));
        if all(~isnan(tMeta)) && t >= max(tMeta)
            set(hTit, 'String', sprintf('t = %5.2f s   ·   cruzan la meta en %.3f s', t, min(tMeta)));
        else
            set(hTit, 'String', sprintf('t = %5.2f s', t));
        end
        drawnow;
        if strcmpi(ext, '.mp4'), writeVideo(vid, getframe(fig)); else, guardarFotograma(fig, archivo, k == 1, fps); end
    end
    if strcmpi(ext, '.mp4'), close(vid); end
end

function pista = generarSkidpad(geom, ds)
% GENERARSKIDPAD  Camino del skidpad en 8 (reglamento FS): entrada recta,
%   2 vueltas al círculo derecho (horario), 2 al izquierdo (antihorario) y salida.
%     entradas: geom.R = radio de la línea central [m], ds = separación entre puntos [m]
%     salida:   pista.xy    = puntos del camino [x y] (N x 2)
%               pista.parte = tramo de cada punto: 1 entrada, 2 dcho, 3 izdo, 4 salida
    R = geom.R;

    % 1) Entrada: recta de (0,-15) a (0,0)
    y  = (-15:ds:0)';
    t1 = [zeros(size(y)), y];

    % 2) Círculo derecho, centro (+R,0). Empieza en el cruce (theta = pi) y baja: horario
    th = (pi : -ds/R : pi - 4*pi)';
    t2 = [R + R*cos(th), R*sin(th)];

    % 3) Círculo izquierdo, centro (-R,0). Empieza en el cruce (theta = 0) y sube: antihorario
    th = (0 : ds/R : 4*pi)';
    t3 = [-R + R*cos(th), R*sin(th)];

    % 4) Salida: recta de (0,0) a (0,15)
    y  = (0:ds:15)';
    t4 = [zeros(size(y)), y];

    % Todo seguido (quitando el primer punto de cada tramo, que repite el cruce)
    pista.xy    = [t1; t2(2:end,:); t3(2:end,:); t4(2:end,:)];
    pista.parte = [ones(size(t1,1),1); 2*ones(size(t2,1)-1,1); 3*ones(size(t3,1)-1,1); 4*ones(size(t4,1)-1,1)];
end

function hist = simularE2(p, ctrl, geom, pista, dt, modelo, coche)
% SIMULARE2  Skidpad en 8 según el reglamento FS: entrada, 2 vueltas a la derecha,
%   2 a la izquierda y salida. Se cronometran la 2.ª y la 4.ª; el tiempo final es su media.
%     entradas: p, ctrl (ctrl.v_skid ya planificada), geom, pista (de generarSkidpad),
%               dt = paso [s], modelo = el coche (bici, 4R o TV), coche = módulos (Coche.m)
%     salida:   hist con la trayectoria, los tiempos y si se ha salido del carril
    xy = pista.xy;  N = size(xy,1);
    v  = ctrl.v_skid;                                % velocidad que ha decidido el coche
    z  = [xy(1,1); xy(1,2); pi/2; v; 0; 0];          % sale lanzado desde abajo, mirando hacia arriba
    mem.idx = 1;  e_int = 0;  t = 0;

    % Líneas de cronometraje: inicio de cada vuelta y salida
    i2 = find(pista.parte == 2, 1);  i3 = find(pista.parte == 3, 1);  i4 = find(pista.parte == 4, 1);
    marcas = [i2, round((i2+i3)/2), i3, round((i3+i4)/2), i4];
    tMarca = nan(1,5);

    Nmax = round(60/dt);                             % como mucho 60 s
    hist.t = nan(1,Nmax);  hist.X = nan(1,Nmax);  hist.Y = nan(1,Nmax);  hist.psi = nan(1,Nmax);
    hist.delta = nan(1,Nmax);  hist.fuera = false(1,Nmax);

    for k = 1:Nmax
        % 1-3) Piloto + coche
        [delta, mem] = coche.lateral(coche.estado(z), xy, p, mem);           % volante
        [Fx, e_int]  = coche.controlPI(v, 0, z(4), e_int, dt, ctrl, p);      % empuje
        z = modelo(z, [Fx; delta], p, dt);
        t = t + dt;
        i = mem.idx;

        % 4) Cronómetro: apunta el tiempo al pasar por cada línea
        for m = 1:5
            if isnan(tMarca(m)) && i >= marcas(m), tMarca(m) = t; end
        end

        % 5) ¿Fuera del carril? Distancia al centro del círculo en el que está
        switch pista.parte(i)
            case 2,    rad = hypot(z(1) - geom.R, z(2));  fuera = rad < geom.R_in || rad > geom.R_out;
            case 3,    rad = hypot(z(1) + geom.R, z(2));  fuera = rad < geom.R_in || rad > geom.R_out;
            otherwise, fuera = abs(z(1)) > (geom.R_out - geom.R_in)/2;   % en las rectas
        end

        hist.t(k) = t;  hist.X(k) = z(1);  hist.Y(k) = z(2);  hist.psi(k) = z(3);
        hist.delta(k) = delta;  hist.fuera(k) = fuera;
        if i >= N - 1, break; end                    % ha llegado al final de la salida
    end

    % Recorta lo que no se ha usado y calcula los tiempos
    f = 1:k;
    hist.t = hist.t(f);  hist.X = hist.X(f);  hist.Y = hist.Y(f);  hist.psi = hist.psi(f);
    hist.delta = hist.delta(f);  hist.fuera = hist.fuera(f);
    hist.tDcha  = tMarca(3) - tMarca(2);             % vuelta 2 (derecha)
    hist.tIzda  = tMarca(5) - tMarca(4);             % vuelta 4 (izquierda)
    hist.tFinal = (hist.tDcha + hist.tIzda)/2;       % como el reglamento
    hist.fueraCarril = any(hist.fuera);
end

function dibujarSkidpad(ax, geom, pista)
% DIBUJARSKIDPAD  Carriles, conos (azules dentro, amarillos fuera) y camino del 8.
    hold(ax, 'on');  axis(ax, 'equal');  grid(ax, 'on');  box(ax, 'off');
    set(ax, 'Color','w', 'FontSize', 9);
    th = linspace(0, 2*pi, 200);
    for c = [-1 1]                                       % círculo izquierdo y derecho
        cx = c*geom.R;
        patch(ax, [cx + geom.R_out*cos(th), cx + geom.R_in*cos(fliplr(th))], ...
                  [geom.R_out*sin(th),      geom.R_in*sin(fliplr(th))], ...
                  [0.93 0.93 0.93], 'EdgeColor','none');                   % asfalto del carril
        a16 = linspace(0, 2*pi, 17);  a16(end) = [];
        a13 = linspace(0, 2*pi, 14);  a13(end) = [];
        plot(ax, cx + geom.R_in*cos(a16),  geom.R_in*sin(a16),  'o', 'MarkerSize', 4, ...
            'MarkerFaceColor', [0.12 0.38 0.85], 'MarkerEdgeColor','none');   % 16 azules
        plot(ax, cx + geom.R_out*cos(a13), geom.R_out*sin(a13), 'o', 'MarkerSize', 4, ...
            'MarkerFaceColor', [0.98 0.78 0.10], 'MarkerEdgeColor','none');   % 13 amarillos
    end
    plot(ax, pista.xy(:,1), pista.xy(:,2), ':', 'Color', [0.35 0.35 0.35]);   % camino ideal
    xlim(ax, [-2*geom.R-3, 2*geom.R+3]);  ylim(ax, [-16, 16]);
    xlabel(ax, 'X [m]');  ylabel(ax, 'Y [m]');
end

function animarSkidpad(geom, pista, E2, nombres, colores, cada, archivo, lento)
% ANIMARSKIDPAD  Repite el skidpad con un panel por coche, uno al lado del otro.
%   En cada panel: el 8 con sus conos, el coche, su estela y, al terminar, su tiempo.
%   Borde rojo = el coche pisa fuera del carril.
%     cada    = pasos de la simulación que se saltan entre fotogramas (más = más rápido)
%     archivo = '' (no se guarda), 'algo.gif' o 'algo.mp4'
%     lento   = cámara lenta del vídeo (1 = tiempo real, 2 = la mitad de rápido...)
    if nargin < 7, archivo = ''; end
    if nargin < 8, lento = 1; end
    nC = numel(E2);  tinta = [0.13 0.15 0.19];  rojo = [0.86 0.12 0.15];
    fig = figure('Name','E2 · Animación del skidpad', 'Color','w', 'Position',[60 80 1500 560]);
    try, theme(fig,'light'); catch, end
    forma = [1.6 0; -1.0 0.8; -0.5 0; -1.0 -0.8];             % flecha del coche (exagerada) [m]
    for c = 1:nC
        ax(c) = subplot(1, nC, c);
        dibujarSkidpad(ax(c), geom, pista);
        hT(c) = plot(ax(c), NaN, NaN, '-', 'Color', colores{c}, 'LineWidth', 2);
        hC(c) = patch(ax(c), 'Vertices', forma, 'Faces', 1:4, 'FaceColor', colores{c}, 'EdgeColor', tinta);
        hTit(c) = title(ax(c), nombres{c}, 'FontSize', 13, 'Color', tinta);
        hDat(c) = text(ax(c), 0, -geom.R_out - 2.2, '', 'HorizontalAlignment', 'center', 'FontSize', 11, 'Color', tinta);
    end

    % ----- Guardar (opcional) -----
    dtSim = E2{1}.t(2) - E2{1}.t(1);
    fps = 1/(cada*dtSim*lento);
    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4'), vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = fps;  open(vid); end

    % ----- Bucle -----
    nMax = max(cellfun(@(h) numel(h.t), E2));
    for k = unique([1:cada:nMax, nMax])
        for c = 1:nC
            h = E2{c};  kk = min(k, numel(h.t));
            ini = max(1, kk - round(3/dtSim));                    % estela de los últimos 3 s
            set(hT(c), 'XData', h.X(ini:kk), 'YData', h.Y(ini:kk));
            R = [cos(h.psi(kk)) -sin(h.psi(kk)); sin(h.psi(kk)) cos(h.psi(kk))];
            q = (R*forma')';
            if h.fuera(kk), borde = rojo; else, borde = tinta; end
            set(hC(c), 'Vertices', [h.X(kk) + q(:,1), h.Y(kk) + q(:,2)], 'EdgeColor', borde, ...
                'LineWidth', 1 + 1.5*h.fuera(kk));
            if kk == numel(h.t)
                set(hTit(c), 'String', sprintf('%s · %.3f s', nombres{c}, h.tFinal));
                set(hDat(c), 'String', sprintf('dcha %.3f s  ·  izda %.3f s', h.tDcha, h.tIzda));
            else
                set(hDat(c), 'String', sprintf('t = %.1f s', h.t(kk)));
            end
        end
        drawnow;
        if strcmpi(ext, '.mp4'), writeVideo(vid, getframe(fig)); else, guardarFotograma(fig, archivo, k == 1, fps); end
    end
    if strcmpi(ext, '.mp4'), close(vid); end
end

function [centro, cono_izq, cono_der] = generarCircuito(ancho)
% GENERARCIRCUITO  Circuito de autocross "raro" (mismas salidas que generarPista de la P4).
%   Recta larga de ~100 m que acaba en una horquilla cerrada (frenada fuerte),
%   eses, una curva rápida por arriba, una chicane a la izquierda y vuelta a la
%   recta. Unos 400 m. La forma sale de unos puntos de control
%   unidos con una curva suave (spline) que se cierra sobre sí misma.
%     entrada: ancho = ancho del carril [m]
%     salidas: centro = línea central [x y] (la TRAYECTORIA que se le da al coche)
%              cono_izq, cono_der = conos azules (izq.) y amarillos (dcha.)
    Pc = [  0   0;  40   0;  80   0;  96   6;  98  20;  86  28;  70  24;  56  30;
           52  44;  38  52;  18  50;   8  42;  -6  46; -24  50; -40  42; -44  26;
          -32  18; -30   6; -40  -6; -34 -20; -18 -20;  -8  -8];

    % Spline cerrada: se repiten los puntos 3 veces y se usa la vuelta del medio
    Q = [Pc; Pc; Pc];  n = size(Pc,1);
    d = [0; cumsum(hypot(diff(Q(:,1)), diff(Q(:,2))))];          % distancia a lo largo
    s = linspace(d(n+1), d(2*n+1), 801)';  s(end) = [];          % una vuelta, 800 puntos
    centro = [spline(d, Q(:,1), s), spline(d, Q(:,2), s)];

    % Conos a cada lado (perpendicular a la trayectoria)
    dx = gradient(centro(:,1));  dy = gradient(centro(:,2));  Ln = hypot(dx, dy);
    nx = -dy./Ln;  ny = dx./Ln;
    cono_izq = [centro(:,1) + ancho/2*nx, centro(:,2) + ancho/2*ny];
    cono_der = [centro(:,1) - ancho/2*nx, centro(:,2) - ancho/2*ny];
end

function dibujarCircuito(ax, centro, cono_izq, cono_der)
% DIBUJARCIRCUITO  Asfalto, conos (azules izq., amarillos dcha.), línea central y salida.
    hold(ax, 'on');  axis(ax, 'equal');  box(ax, 'off');
    set(ax, 'Color','w', 'FontSize', 9, 'XColor',[0.55 0.58 0.62], 'YColor',[0.55 0.58 0.62]);
    N = size(centro,1);  i2 = [2:N 1];
    V = [cono_izq; cono_der];  F = [(1:N)', i2', N+i2', N+(1:N)'];
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.86 0.87 0.89], 'EdgeColor', 'none');   % asfalto
    plot(ax, centro([1:N 1],1), centro([1:N 1],2), ':', 'Color', [1 1 1], 'LineWidth', 1.2);   % línea central
    plot(ax, cono_izq(1:4:end,1), cono_izq(1:4:end,2), 'o', 'MarkerSize', 3.5, ...
        'MarkerFaceColor', [0.12 0.38 0.85], 'MarkerEdgeColor', 'none');
    plot(ax, cono_der(1:4:end,1), cono_der(1:4:end,2), 'o', 'MarkerSize', 3.5, ...
        'MarkerFaceColor', [0.98 0.78 0.10], 'MarkerEdgeColor', 'none');
    plot(ax, [cono_izq(1,1) cono_der(1,1)], [cono_izq(1,2) cono_der(1,2)], 'k-', 'LineWidth', 3);  % salida/meta
    pad = 6;
    xlim(ax, [min(V(:,1))-pad, max(V(:,1))+pad]);  ylim(ax, [min(V(:,2))-pad, max(V(:,2))+pad]);
end

function hist = simularE3(p, ctrl, centro, ancho, nVueltas, dt, modelo, coche)
% SIMULARE3  Autocross + Trackdrive (P4): el coche sale parado y da nVueltas al circuito.
%   La 1.ª vuelta es el Autocross; las nVueltas juntas son el Trackdrive.
%   El coche solo recibe la línea central (trayectoria) y su propio estado.
%     salida: hist con la trayectoria, tiempo de cada vuelta, salidas de pista y errores
    plan = coche.perfil(centro, ctrl, p);            % PLANIFICACIÓN: velocidad en cada punto
    N = size(centro,1);
    dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
    z = [centro(1,1); centro(1,2); dir0; 0; 0; 0];   % parado en la línea de salida
    mem.idx = 1;  mem.vueltas = 0;  e_int = 0;  t = 0;

    nRec = 25;  Nmax = round(nVueltas*sum(plan.ds)/3/dt);     % límite: ir a 3 m/s de media
    nR = floor(Nmax/nRec) + 1;
    hist.t = nan(1,nR); hist.X = nan(1,nR); hist.Y = nan(1,nR); hist.psi = nan(1,nR);
    hist.vx = nan(1,nR); hist.vref = nan(1,nR); hist.ect = nan(1,nR); hist.s = nan(1,nR);
    hist.r = nan(1,nR); hist.delta = nan(1,nR); hist.vy = nan(1,nR); hist.Fx = nan(1,nR); hist.vuelta = nan(1,nR); hist.nSal = nan(1,nR);
    hist.tVuelta = nan(1,nVueltas);  hist.salidas = 0;  hist.errMax = 0;
    fuera = false;  vAnt = 0;  tAnt = 0;  r = 0;

    for k = 1:Nmax
        est = coche.estado(z);
        % 1) Volante: Pure Pursuit sobre la línea central
        [delta, mem] = coche.lateral(est, centro, p, mem);
        i = mem.idx;  j = mod(i, N) + 1;
        % 2) Pedales: velocidad del perfil + feedforward con la aceleración del perfil
        v_ref = plan.v(i);
        a_ref = (plan.v(j)^2 - v_ref^2)/(2*plan.ds(i));
        [Fx, e_int] = coche.controlPI(v_ref, a_ref, z(4), e_int, dt, ctrl, p);
        % 3) El coche se mueve (aquí dentro va el TV si es el modelo con TV)
        z = modelo(z, [Fx; delta], p, dt);
        t = t + dt;

        % Juez: error lateral respecto a la línea central (con signo, + = izquierda)
        tang = atan2(centro(j,2)-centro(i,2), centro(j,1)-centro(i,1));
        ect  = -sin(tang)*(z(1)-centro(i,1)) + cos(tang)*(z(2)-centro(i,2));
        ahoraFuera = abs(ect) > ancho/2;
        if ahoraFuera && ~fuera, hist.salidas = hist.salidas + 1; end
        fuera = ahoraFuera;  hist.errMax = max(hist.errMax, abs(ect));

        % Cronómetro: cada vez que el coche pasa por la línea de meta
        if mem.vueltas > vAnt
            vAnt = mem.vueltas;  hist.tVuelta(vAnt) = t - tAnt;  tAnt = t;
        end
        if mod(k-1, nRec) == 0
            r = r + 1;
            hist.t(r) = t;  hist.X(r) = z(1);  hist.Y(r) = z(2);  hist.psi(r) = z(3);
            hist.vx(r) = z(4);  hist.vref(r) = v_ref;  hist.ect(r) = ect;  hist.s(r) = i;
            hist.r(r) = z(6);  hist.delta(r) = delta;  hist.vy(r) = z(5);  hist.Fx(r) = Fx;  hist.vuelta(r) = mem.vueltas + 1;  hist.nSal(r) = hist.salidas;
        end
        if mem.vueltas >= nVueltas || any(~isfinite(z)), break; end
    end
    f = 1:r;
    for c = {'t','X','Y','psi','vx','vref','ect','s','r','delta','vy','Fx','vuelta','nSal'}, hist.(c{1}) = hist.(c{1})(f); end
    hist.plan       = plan;
    hist.tAutocross = hist.tVuelta(1);
    hist.tTrackdrive = sum(hist.tVuelta);
end

function animarE3(centro, cono_izq, cono_der, E3, nombres, colores, coche, vueltasAnim, cada, archivo, lento)
% ANIMARE3  Repite la carrera del E3 con los coches como flechas.
%   Izquierda: el circuito. Arriba a la derecha: velocidad planificada y la de cada coche.
%   Abajo a la derecha: el "salpicadero" de cada coche. Borde rojo = fuera de la pista.
%     vueltasAnim = cuántas vueltas se animan;  cada = fotogramas que se saltan (más = más rápido)
%     archivo = '' (no se guarda), 'algo.gif' o 'algo.mp4'
%     lento   = cámara lenta del vídeo (1 = tiempo real, 2 = la mitad de rápido...)
    if nargin < 10, archivo = ''; end
    if nargin < 11, lento = 1; end
    p = coche.p;  nC = numel(E3);
    tinta = [0.13 0.15 0.19];  gris = [0.45 0.48 0.53];
    fig = figure('Name','E3 · Carrera', 'Color','w', 'Position',[40 40 1360 700]);
    try, theme(fig,'light'); catch, end

    % ----- Circuito -----
    axP = axes('Parent', fig, 'Position', [0.03 0.07 0.58 0.86]);
    dibujarCircuito(axP, centro, cono_izq, cono_der);
    forma = [2.4 0; -1.5 1.1; -0.8 0; -1.5 -1.1];              % flecha del coche (exagerada) [m]
    for c = 1:nC
        hT(c) = plot(axP, NaN, NaN, '-', 'Color', colores{c}, 'LineWidth', 2);
        hC(c) = patch(axP, 'XData', NaN, 'YData', NaN, 'FaceColor', colores{c}, 'EdgeColor', tinta, 'LineWidth', 1);
    end
    legend(axP, hC, nombres, 'Location','southoutside', 'Orientation','horizontal', 'Box','off', 'FontSize', 10);
    hTit = title(axP, '', 'FontSize', 13, 'Color', tinta);

    % ----- Velocidad a lo largo de la vuelta -----
    plan = E3{1}.plan;  sP = [0; cumsum(plan.ds(1:end-1))];
    axV = axes('Parent', fig, 'Position', [0.67 0.58 0.31 0.34]);  hold(axV,'on');  grid(axV,'on');
    plot(axV, sP, plan.v*3.6, '--', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.2);
    for c = 1:nC
        hV(c) = plot(axV, NaN, NaN, 'o', 'MarkerSize', 9, 'MarkerFaceColor', colores{c}, 'MarkerEdgeColor', 'w');
    end
    xlim(axV, [0 sP(end)]);  ylim(axV, [0 max(plan.v)*3.6*1.1]);
    xlabel(axV, 'distancia en la vuelta [m]');  ylabel(axV, 'km/h');
    title(axV, 'Velocidad: planificada (- -) y real (●)', 'Color', tinta);

    % ----- Salpicadero -----
    axD = axes('Parent', fig, 'Position', [0.67 0.06 0.31 0.42]);  axis(axD, 'off');  hold(axD, 'on');
    xlim(axD, [0 1]);  ylim(axD, [0 1]);
    for c = 1:nC
        y0 = 1 - (c-0.5)/nC;
        rectangle('Parent', axD, 'Position', [0 y0-0.04 0.035 0.08], 'FaceColor', colores{c}, 'EdgeColor', 'none');
        text(axD, 0.06, y0+0.06, nombres{c}, 'FontWeight','bold', 'FontSize', 11, 'Color', tinta);
        hD(c) = text(axD, 0.06, y0-0.04, '', 'FontSize', 10, 'Color', gris, 'FontName', 'Courier');
    end

    % ----- Guardar (opcional) -----
    dtSim = E3{1}.t(2) - E3{1}.t(1);
    fps = 1/(cada*dtSim*lento);
    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4'), vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = fps;  open(vid); end

    % ----- Bucle -----
    tFin = min(cellfun(@(h) sumaVueltas(h.tVuelta, vueltasAnim), E3));
    nMax = max(cellfun(@(h) find(h.t <= tFin, 1, 'last'), E3));
    for k = unique([1:cada:nMax, nMax])
        for c = 1:nC
            h = E3{c};  kk = min(k, numel(h.t));
            ini = max(1, kk - 80);                                   % estela de 4 s
            set(hT(c), 'XData', h.X(ini:kk), 'YData', h.Y(ini:kk));
            R = [cos(h.psi(kk)) -sin(h.psi(kk)); sin(h.psi(kk)) cos(h.psi(kk))];
            q = (R*forma')';
            fuera = abs(h.ect(kk)) > 1.5;
            if fuera, borde = [0.86 0.12 0.15]; else, borde = tinta; end
            set(hC(c), 'XData', h.X(kk) + q(:,1), 'YData', h.Y(kk) + q(:,2), 'EdgeColor', borde, ...
                'LineWidth', 1 + 2*fuera);
            set(hV(c), 'XData', sP(h.s(kk)), 'YData', h.vx(kk)*3.6);
            txt = sprintf('%5.1f km/h  vuelta %d  salidas %d', h.vx(kk)*3.6, h.vuelta(kk), h.nSal(kk));
            if c == nC                                               % el coche con TV: volante y Mz
                zk = [h.X(kk); h.Y(kk); h.psi(kk); h.vx(kk); h.vy(kk); h.r(kk)];
                Mz = coche.controlTV(zk, [0; h.delta(kk)], p);
                if Mz > 5, lado = '-> empuja más la DCHA'; elseif Mz < -5, lado = '-> empuja más la IZDA'; else, lado = ''; end
                txt = sprintf('%s\nvolante %+5.1f°   Mz %+4.0f N·m %s', txt, h.delta(kk)*180/pi, Mz, lado);
            end
            set(hD(c), 'String', txt);
        end
        set(hTit, 'String', sprintf('t = %5.1f s', E3{1}.t(min(k, numel(E3{1}.t)))));
        drawnow;
        if strcmpi(ext, '.mp4'), writeVideo(vid, getframe(fig)); else, guardarFotograma(fig, archivo, k == 1, fps); end
    end
    if strcmpi(ext, '.mp4'), close(vid); end
end

function t = sumaVueltas(tV, n)
% Tiempo hasta acabar la vuelta n (o hasta donde haya llegado el coche)
    tV = tV(1:min(n, numel(tV)));  t = sum(tV(~isnan(tV)));
end

function animarKr(centro, cono_izq, cono_der, EKr, nombres, colores, Krs, coche, nVueltas, cada, gifName)
% ANIMARKR  Carrera en el circuito entre el mismo coche con distintos Kr.
%   ORIGEN: propio
%   Izquierda: el circuito con los coches como flechas. Derecha: el marcador de
%   cada coche (tiempo, vuelta, salidas y el momento Mz que pide su TV).
%   Cuando un coche termina, se queda parado y aparece el instante exacto en
%   que cruza la meta. Al final, la clasificación.
%     Krs      = Kr de cada coche (para calcular su Mz)
%     nVueltas = vueltas de la carrera;  cada = fotogramas que se saltan (más = más rápido)
%     gifName  = nombre de un .gif para guardar la animación ('' = no se guarda; MATLAB R2022a o más nuevo)
    p = coche.p;  nC = numel(EKr);
    tinta = [0.13 0.15 0.19];  gris = [0.45 0.48 0.53];  verde = [0.10 0.55 0.30];  rojo = [0.86 0.12 0.15];
    fig = figure('Name','E3 · Carrera entre distintos Kr', 'Color','w', 'Position',[40 40 1360 700]);
    try, theme(fig,'light'); catch, end

    % ----- Instante exacto en que cada coche cruza la meta -----
    tMeta = zeros(1,nC);  kMeta = zeros(1,nC);
    for c = 1:nC
        h = EKr{c};
        tV = h.tVuelta(1:min(nVueltas, numel(h.tVuelta)));  tMeta(c) = sum(tV(~isnan(tV)));
        kMeta(c) = find(h.t <= tMeta(c), 1, 'last');
    end
    [~, orden] = sort(tMeta);

    % ----- Circuito -----
    axP = axes('Parent', fig, 'Position', [0.03 0.07 0.58 0.86]);
    dibujarCircuito(axP, centro, cono_izq, cono_der);
    forma = [2.4 0; -1.5 1.1; -0.8 0; -1.5 -1.1];              % flecha del coche (exagerada) [m]
    for c = 1:nC
        hT(c) = plot(axP, NaN, NaN, '-', 'Color', colores{c}, 'LineWidth', 2);
        hC(c) = patch(axP, 'XData', NaN, 'YData', NaN, 'FaceColor', colores{c}, 'EdgeColor', tinta, 'LineWidth', 1);
    end
    legend(axP, hC, nombres, 'Location','southoutside', 'Orientation','horizontal', 'Box','off', 'FontSize', 10);
    hTit = title(axP, '', 'FontSize', 13, 'Color', tinta);

    % ----- Marcador -----
    axD = axes('Parent', fig, 'Position', [0.65 0.10 0.33 0.80]);  axis(axD, 'off');  hold(axD, 'on');
    xlim(axD, [0 1]);  ylim(axD, [0 1]);
    text(axD, 0, 1.02, sprintf('Carrera de %d vueltas · solo cambia K_r', nVueltas), 'FontWeight','bold', 'FontSize', 13, 'Color', tinta);
    for c = 1:nC
        y0 = 0.93 - (c-0.5)*0.80/nC;
        rectangle('Parent', axD, 'Position', [0 y0-0.04 0.03 0.08], 'FaceColor', colores{c}, 'EdgeColor', 'none');
        text(axD, 0.05, y0+0.045, nombres{c}, 'FontWeight','bold', 'FontSize', 12, 'Color', tinta);
        hD(c) = text(axD, 0.05, y0-0.025, '', 'FontSize', 10, 'Color', gris, 'FontName', 'Courier');
        hM(c) = text(axD, 0.62, y0+0.045, '', 'FontWeight','bold', 'FontSize', 12, 'Color', verde);
    end
    hRes = text(axD, 0, 0.02, '', 'FontSize', 12, 'FontWeight','bold', 'Color', tinta);

    % ----- Bucle -----
    nMax = max(kMeta);
    pasos = unique([1:cada:nMax, kMeta, nMax]);                % se pasa justo por el instante de cada meta
    for k = pasos
        for c = 1:nC
            h = EKr{c};  kk = min(k, kMeta(c));                 % el que ya ha llegado se queda en la meta
            ini = max(1, kk - 80);                              % estela de 4 s
            set(hT(c), 'XData', h.X(ini:kk), 'YData', h.Y(ini:kk));
            R = [cos(h.psi(kk)) -sin(h.psi(kk)); sin(h.psi(kk)) cos(h.psi(kk))];
            q = (R*forma')';
            fuera = abs(h.ect(kk)) > 1.5;
            if fuera, borde = rojo; else, borde = tinta; end
            set(hC(c), 'XData', h.X(kk) + q(:,1), 'YData', h.Y(kk) + q(:,2), 'EdgeColor', borde, 'LineWidth', 1 + 2*fuera);
            % momento que pide el TV de este coche, con su Kr
            pc = p;  pc.Kr = Krs(c);
            zk = [h.X(kk); h.Y(kk); h.psi(kk); h.vx(kk); 0; h.r(kk)];
            Mz = coche.controlTV(zk, [0; h.delta(kk)], pc);
            set(hD(c), 'String', sprintf('t %6.2f s · %5.1f km/h · vuelta %d · salidas %d\nMz %+5.0f N·m', ...
                h.t(kk), h.vx(kk)*3.6, min(h.vuelta(kk), nVueltas), h.nSal(kk), Mz));
            if k >= kMeta(c)
                set(hM(c), 'String', sprintf('META %.2f s  (%dº)', tMeta(c), find(orden == c)));
            end
        end
        set(hTit, 'String', sprintf('t = %5.2f s', EKr{orden(end)}.t(min(k, kMeta(orden(end))))));
        if k == nMax
            set(hTit, 'String', sprintf('t = %5.2f s', tMeta(orden(end))));
            set(hRes, 'String', sprintf('Gana %s en %.2f s · %.2f s antes que el último', ...
                nombres{orden(1)}, tMeta(orden(1)), tMeta(orden(end)) - tMeta(orden(1))));
        end
        drawnow;
        if ~isempty(gifName)
            try, exportgraphics(fig, gifName, 'Append', k > 1); catch, end
        end
    end

    % ----- Clasificación en la ventana de comandos -----
    fprintf('\n   Clasificación (%d vueltas)\n', nVueltas);
    for i = 1:nC
        c = orden(i);
        fprintf('   %dº  %-16s %7.2f s   (+%.2f s)   salidas %d\n', i, nombres{c}, tMeta(c), tMeta(c) - tMeta(orden(1)), EKr{c}.salidas);
    end
end

function animarMz(centro, cono_izq, cono_der, h, coche, nVueltas, cada, archivo)
% ANIMARMZ  Una vuelta del coche con TV enseñando el momento Mz que pide en cada instante.
%   ORIGEN: propio
%   Izquierda: el circuito y el coche con su estela.
%   Derecha, arriba: el coche visto desde arriba con una flecha en cada rueda
%   (más larga en el lado que empuja más) y el valor de Mz.
%   Derecha, abajo: la gráfica de Mz frente al tiempo, que se va dibujando.
%     h        = historial de simularE3 del coche con TV
%     nVueltas = vueltas que se animan;  cada = fotogramas que se saltan (más = más rápido)
%     archivo  = '' (no se guarda), 'algo.gif' o 'algo.mp4'
    p = coche.p;
    tinta = [0.13 0.15 0.19];  gris = [0.45 0.48 0.53];
    naranja = [1.00 0.42 0.21];  cian = [0.15 0.65 0.90];

    % ----- Mz en cada instante (el mismo cálculo que hace controlTV) -----
    tV = h.tVuelta(1:min(nVueltas, numel(h.tVuelta)));  tFin = sum(tV(~isnan(tV)));
    kFin = find(h.t <= tFin, 1, 'last');
    Mz = zeros(1, kFin);
    for k = 1:kFin
        zk = [h.X(k); h.Y(k); h.psi(k); h.vx(k); 0; h.r(k)];
        Mz(k) = coche.controlTV(zk, [0; h.delta(k)], p);
    end

    fig = figure('Name','TV · Momento pedido en una vuelta', 'Color','w', 'Position',[40 40 1360 640]);
    try, theme(fig,'light'); catch, end

    % ----- Circuito -----
    axP = axes('Parent', fig, 'Position', [0.03 0.08 0.56 0.84]);
    dibujarCircuito(axP, centro, cono_izq, cono_der);
    hEst = plot(axP, NaN, NaN, '-', 'Color', naranja, 'LineWidth', 2.5);
    forma = [2.4 0; -1.5 1.1; -0.8 0; -1.5 -1.1];
    hCoche = patch(axP, 'XData', NaN, 'YData', NaN, 'FaceColor', [0.16 0.29 0.72], 'EdgeColor', tinta);
    hTit = title(axP, '', 'FontSize', 13, 'Color', tinta);

    % ----- Coche visto desde arriba (morro hacia arriba) -----
    axC = axes('Parent', fig, 'Position', [0.62 0.52 0.16 0.42]);  hold(axC, 'on');  axis(axC, 'equal', 'off');
    xlim(axC, [-2 2]);  ylim(axC, [-1.4 2.0]);
    rectangle('Parent', axC, 'Position', [-0.3 -1.0 0.6 2.0], 'Curvature', 0.4, 'FaceColor', [0.16 0.29 0.72], 'EdgeColor', tinta);
    ruedas = [-0.6 0.7; 0.6 0.7; -0.6 -0.7; 0.6 -0.7];            % [x y] de DI, DD, TI, TD
    for w = 1:4
        rectangle('Parent', axC, 'Position', [ruedas(w,1)-0.12 ruedas(w,2)-0.3 0.24 0.6], 'FaceColor', [0.1 0.1 0.12], 'EdgeColor', 'none');
        hF(w) = quiver(axC, ruedas(w,1) + 0.4*sign(ruedas(w,1)), ruedas(w,2) - 0.3, 0, 0.6, 0, ...
            'LineWidth', 3, 'MaxHeadSize', 0.5, 'Color', gris);
    end
    hArco  = plot(axC, NaN, NaN, '-', 'Color', tinta, 'LineWidth', 2);
    hPunta = plot(axC, NaN, NaN, 'o', 'MarkerFaceColor', tinta, 'MarkerEdgeColor', tinta, 'MarkerSize', 7);   % punta del giro

    axT = axes('Parent', fig, 'Position', [0.79 0.52 0.20 0.42]);  axis(axT, 'off');  xlim(axT, [0 1]);  ylim(axT, [0 1]);
    hMz   = text(axT, 0, 0.80, '', 'FontSize', 26, 'FontWeight', 'bold', 'Color', naranja);
    hLado = text(axT, 0, 0.60, '', 'FontSize', 12, 'Color', tinta);
    hDat  = text(axT, 0, 0.30, '', 'FontSize', 11, 'Color', gris, 'FontName', 'Courier');

    % ----- Mz frente al tiempo -----
    axM = axes('Parent', fig, 'Position', [0.64 0.09 0.34 0.33]);  hold(axM, 'on');  grid(axM, 'on');
    plot(axM, [0 tFin], [ p.Mz_max  p.Mz_max], '--', 'Color', gris);
    plot(axM, [0 tFin], [-p.Mz_max -p.Mz_max], '--', 'Color', gris);
    hCurva = plot(axM, NaN, NaN, '-', 'Color', naranja, 'LineWidth', 1.6);
    hPunto = plot(axM, NaN, NaN, 'o', 'MarkerFaceColor', naranja, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
    xlim(axM, [0 tFin]);  ylim(axM, 1.15*p.Mz_max*[-1 1]);
    xlabel(axM, 't [s]');  ylabel(axM, 'M_z [N·m]');  title(axM, 'Momento pedido durante la vuelta', 'Color', tinta);

    % ----- Guardar (opcional) -----
    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4')
        vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = 15;  open(vid);
    end

    % ----- Bucle -----
    for k = unique([1:cada:kFin, kFin])
        ini = max(1, k - 60);
        set(hEst, 'XData', h.X(ini:k), 'YData', h.Y(ini:k));
        R = [cos(h.psi(k)) -sin(h.psi(k)); sin(h.psi(k)) cos(h.psi(k))];
        q = (R*forma')';
        set(hCoche, 'XData', h.X(k) + q(:,1), 'YData', h.Y(k) + q(:,2));

        % flechas: el mismo reparto que pasoDinamico4R (+ derecha / - izquierda si Mz > 0)
        m  = Mz(k);  dF = 0.5*m/p.Mz_max;                    % cuánto se alarga o acorta cada flecha
        Lw = 0.6 + dF*[-1 1 -1 1];                           % [DI DD TI TD]
        for w = 1:4
            if Lw(w) > 0.6 + 0.02, c = naranja; elseif Lw(w) < 0.6 - 0.02, c = cian; else, c = gris; end
            set(hF(w), 'VData', max(Lw(w), 0.08), 'Color', c);
        end
        if abs(m) > 5                                         % flecha curva del giro que provoca Mz
            a = linspace(20, 160, 25)*pi/180;  if m < 0, a = fliplr(a); end     % Mz > 0: gira a la izquierda
            set(hArco, 'XData', 1.5*cos(a), 'YData', 1.5*sin(a) + 0.2);
            set(hPunta, 'XData', 1.5*cos(a(end)), 'YData', 1.5*sin(a(end)) + 0.2);
        else
            set(hArco, 'XData', NaN, 'YData', NaN);  set(hPunta, 'XData', NaN, 'YData', NaN);
        end

        set(hMz, 'String', sprintf('%+.0f N·m', m));
        if m > 5,  lado = 'empuja más la DERECHA'; elseif m < -5, lado = 'empuja más la IZQUIERDA'; else, lado = 'no pide nada'; end
        set(hLado, 'String', lado);
        set(hDat, 'String', sprintf('%5.1f km/h\nvolante %+5.1f°\nt = %5.1f s', h.vx(k)*3.6, h.delta(k)*180/pi, h.t(k)));
        set(hCurva, 'XData', h.t(1:k), 'YData', Mz(1:k));
        set(hPunto, 'XData', h.t(k), 'YData', m);
        set(hTit, 'String', sprintf('K_r = %d  ·  t = %5.1f s', p.Kr, h.t(k)));
        drawnow;

        if strcmpi(ext, '.gif')
            [img, mapa] = rgb2ind(frame2im(getframe(fig)), 128);
            if k == 1
                imwrite(img, mapa, archivo, 'gif', 'LoopCount', Inf, 'DelayTime', 1/15);
            else
                imwrite(img, mapa, archivo, 'gif', 'WriteMode', 'append', 'DelayTime', 1/15);
            end
        elseif strcmpi(ext, '.mp4')
            writeVideo(vid, getframe(fig));
        end
    end
    if strcmpi(ext, '.mp4'), close(vid); end
end

function demoSubviraje(coche, v, R, T, cada, archivo)
% DEMOSUBVIRAJE  Tres coches en la misma curva con el MISMO volante y la MISMA velocidad:
%   ORIGEN: propio
%     1) un coche neutro (misma rigidez y agarre delante y detrás), sin TV
%     2) nuestro coche (subvirador), sin TV
%     3) nuestro coche con vectorización de par (TV)
%   El volante se fija con Ackermann para una curva de radio R:  delta = atan(L/R).
%   El neutro sigue la curva; el subvirador se abre; el TV la corrige con Mz.
%     v = velocidad [m/s],  R = radio de la curva [m],  T = duración [s]
%     cada = fotogramas que se saltan;  archivo = '' / 'algo.gif' / 'algo.mp4'
    p  = coche.p;  ctrl = coche.ctrl;  dt = 0.002;  N = round(T/dt);
    L  = p.ld + p.lt;  delta = atan(L/R);                     % volante fijo (Ackermann)

    pN = p;  pN.Cad = p.Cat;  pN.mu_d = p.mu_t;               % coche neutro
    casos = {pN, coche.modelo4R, 'Coche neutro'; ...
             p,  coche.modelo4R, 'Nuestro coche (subvirador)'; ...
             p,  coche.modeloTV, 'Subvirador + TV'};
    cols  = {[0.15 0.55 0.85], [0.86 0.20 0.30], [1.00 0.42 0.21]};

    % ----- Simulación de los tres (arrancan ya a velocidad v, en el inicio de la curva) -----
    S = cell(1,3);
    for c = 1:3
        pc = casos{c,1};  modelo = casos{c,2};
        z = [0; -R; 0; v; 0; v/R];  e_int = 0;                % en (0,-R) mirando hacia +X
        Hs = zeros(N, 7);
        for k = 1:N
            [Fx, e_int] = coche.controlPI(v, 0, z(4), e_int, dt, ctrl, pc);   % mantiene la velocidad
            Mz = 0;
            if c == 3, Mz = coche.controlTV(z, [Fx; delta], pc); end
            z = modelo(z, [Fx; delta], pc, dt);
            Hs(k,:) = [k*dt, z(1), z(2), z(3), z(4), z(6), Mz];
        end
        S{c} = Hs;
    end

    % ----- Figura: los tres en la misma pantalla -----
    fig = figure('Name','Subviraje: neutro, subvirador y con TV', 'Color','w', 'Position',[40 80 1400 520]);
    try, theme(fig,'light'); catch, end
    th = linspace(-pi/2, pi/2, 200);                          % media vuelta de la curva ideal
    forma = [2.0 0; -1.2 0.9; -0.6 0; -1.2 -0.9];
    lim = [-12, R+8, -R-6, R+6];
    for c = 1:3
        ax(c) = subplot(1,3,c);  hold(ax(c),'on');  axis(ax(c),'equal');  axis(ax(c), lim);  box(ax(c),'on');
        fill(ax(c), [ (R+3)*cos(th), fliplr((R-3)*cos(th)) ], [ (R+3)*sin(th), fliplr((R-3)*sin(th)) ], ...
            [0.92 0.93 0.95], 'EdgeColor', 'none');           % carril de 6 m
        plot(ax(c), R*cos(th), R*sin(th), '--', 'Color', [0.35 0.40 0.48], 'LineWidth', 1.2);   % línea ideal
        hTr(c) = plot(ax(c), NaN, NaN, '-', 'Color', cols{c}, 'LineWidth', 2.5);
        hCa(c) = patch(ax(c), NaN, NaN, cols{c}, 'EdgeColor', 'k');
        hTx(c) = text(ax(c), lim(1)+2, lim(4)-3, '', 'FontSize', 11, 'VerticalAlignment', 'top', 'FontName', 'Courier');
        title(ax(c), casos{c,3}, 'FontSize', 13, 'Color', cols{c});
        set(ax(c), 'XTick', [], 'YTick', []);
    end
    try, sgtitle(fig, sprintf('Mismo volante (%.1f°) y misma velocidad (%.0f km/h) en una curva de R = %.0f m', ...
        delta*180/pi, v*3.6, R), 'FontWeight', 'bold'); catch, end

    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4'), vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = 20;  open(vid); end

    for k = unique([1:cada:N, N])
        for c = 1:3
            Hs = S{c};
            set(hTr(c), 'XData', Hs(1:k,2), 'YData', Hs(1:k,3));
            Rm = [cos(Hs(k,4)) -sin(Hs(k,4)); sin(Hs(k,4)) cos(Hs(k,4))];
            q = (Rm*forma')';
            set(hCa(c), 'XData', Hs(k,2) + q(:,1), 'YData', Hs(k,3) + q(:,2));
            Rreal = Hs(k,5)/max(abs(Hs(k,6)), 1e-3);          % radio que hace: v / r
            dist  = hypot(Hs(k,2), Hs(k,3)) - R;              % cuánto se ha abierto respecto a la línea
            txt = sprintf('radio %5.1f m\nfuera  %+5.2f m', Rreal, dist);
            if c == 3, txt = sprintf('%s\nMz %+5.0f N·m', txt, Hs(k,7)); end
            set(hTx(c), 'String', txt);
        end
        drawnow;
        if strcmpi(ext, '.gif')
            [img, mapa] = rgb2ind(frame2im(getframe(fig)), 128);
            if k == 1, imwrite(img, mapa, archivo, 'gif', 'LoopCount', Inf, 'DelayTime', 1/20);
            else,      imwrite(img, mapa, archivo, 'gif', 'WriteMode', 'append', 'DelayTime', 1/20); end
        elseif strcmpi(ext, '.mp4')
            writeVideo(vid, getframe(fig));
        end
    end
    if strcmpi(ext, '.mp4'), close(vid); end

    fprintf('\n   Subviraje · %.0f km/h, R = %.0f m, volante %.1f°\n', v*3.6, R, delta*180/pi);
    for c = 1:3
        Hs = S{c};  fprintf('   %-28s radio final %5.1f m · se abre %+5.2f m\n', casos{c,3}, ...
            Hs(end,5)/abs(Hs(end,6)), hypot(Hs(end,2), Hs(end,3)) - R);
    end
end

function animarCirculos(centro, cono_izq, cono_der, h, coche, nVueltas, cada, archivo)
% ANIMARCIRCULOS  Una vuelta del coche con TV y el círculo de fricción de cada rueda.
%   ORIGEN: propio
%   Izquierda: el circuito y el coche.  Derecha: las 4 ruedas vistas desde arriba
%   (DI DD arriba, TI TD abajo). En cada una:
%     círculo = mu·Fz: lo máximo que puede dar la rueda. Crece y encoge con el peso que le cae.
%     punto   = la fuerza que hace la rueda (arriba Fx, hacia los lados Fy).
%     rojo    = la rueda está en el borde del círculo: patina.
%     h        = historial de simularE3 del coche con TV
%     nVueltas = vueltas que se animan;  cada = fotogramas que se saltan
%     archivo  = '' (no se guarda), 'algo.gif' o 'algo.mp4'
    p = coche.p;  dt = 0.002;
    tinta = [0.13 0.15 0.19];  gris = [0.45 0.48 0.53];  naranja = [1.00 0.42 0.21];  rojo = [0.86 0.12 0.15];

    tV = h.tVuelta(1:min(nVueltas, numel(h.tVuelta)));  tFin = sum(tV(~isnan(tV)));
    kFin = find(h.t <= tFin, 1, 'last');

    % ----- Fuerzas de cada rueda en cada instante (el mismo paso que hizo la simulación) -----
    Fz = zeros(4,kFin);  Fxr = Fz;  Fyr = Fz;  Fmax = Fz;  kk = Fz;  Mz = zeros(1,kFin);
    for k = 1:kFin
        zk = [h.X(k); h.Y(k); h.psi(k); h.vx(k); h.vy(k); h.r(k)];
        Mz(k) = coche.controlTV(zk, [h.Fx(k); h.delta(k)], p);
        [~, rw] = coche.paso(zk, [h.Fx(k); h.delta(k); Mz(k)], p, dt);
        Fz(:,k) = rw.Fz;  Fxr(:,k) = rw.Fx;  Fyr(:,k) = rw.Fy;  Fmax(:,k) = rw.Fmax;  kk(:,k) = rw.k;
    end

    fig = figure('Name','Círculos de fricción en una vuelta', 'Color','w', 'Position',[40 40 1380 680]);
    try, theme(fig,'light'); catch, end

    % ----- Circuito -----
    axP = axes('Parent', fig, 'Position', [0.03 0.08 0.52 0.84]);
    dibujarCircuito(axP, centro, cono_izq, cono_der);
    hEst = plot(axP, NaN, NaN, '-', 'Color', naranja, 'LineWidth', 2.5);
    forma = [2.4 0; -1.5 1.1; -0.8 0; -1.5 -1.1];
    hCoche = patch(axP, 'XData', NaN, 'YData', NaN, 'FaceColor', [0.16 0.29 0.72], 'EdgeColor', tinta);
    hTit = title(axP, '', 'FontSize', 13, 'Color', tinta);

    % ----- Las 4 ruedas -----
    pos = [0.60 0.53; 0.80 0.53; 0.60 0.07; 0.80 0.07];        % DI DD / TI TD, como vistas desde arriba
    nom = {'Delantera izq.', 'Delantera dcha.', 'Trasera izq.', 'Trasera dcha.'};
    S = 1600;  th = linspace(0, 2*pi, 90);
    for w = 1:4
        axW(w) = axes('Parent', fig, 'Position', [pos(w,:) 0.18 0.34]);  hold(axW(w), 'on');
        axis(axW(w), 'equal');  axis(axW(w), [-S S -S S]);  axis(axW(w), 'off');
        plot(axW(w), [-S S], [0 0], '-', 'Color', [0.88 0.89 0.91]);
        plot(axW(w), [0 0], [-S S], '-', 'Color', [0.88 0.89 0.91]);
        hCir(w) = patch(axW(w), 'Vertices', [cos(th') sin(th')], 'Faces', 1:numel(th), 'FaceColor', [1 0.92 0.86], ...
            'EdgeColor', naranja, 'LineWidth', 2);              % círculo mu·Fz
        hVec(w) = plot(axW(w), NaN, NaN, '-', 'Color', tinta, 'LineWidth', 1.5);
        hPun(w) = plot(axW(w), NaN, NaN, 'o', 'MarkerSize', 9, 'MarkerFaceColor', tinta, 'MarkerEdgeColor', 'w');
        text(axW(w), 0, S*1.15, nom{w}, 'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 11, 'Color', tinta);
        hTxt(w) = text(axW(w), 0, -S*1.18, '', 'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', gris);
    end
    annotation(fig, 'textbox', [0.60 0.92 0.38 0.06], 'String', ...
        'círculo = \mu·F_z  ·  punto = fuerza de la rueda (arriba F_x, lados F_y)  ·  rojo = patina', ...
        'EdgeColor', 'none', 'FontSize', 10, 'Color', gris);

    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4'), vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = 15;  open(vid); end

    % ----- Bucle -----
    for k = unique([1:cada:kFin, kFin])
        ini = max(1, k - 60);
        set(hEst, 'XData', h.X(ini:k), 'YData', h.Y(ini:k));
        R = [cos(h.psi(k)) -sin(h.psi(k)); sin(h.psi(k)) cos(h.psi(k))];
        q = (R*forma')';
        set(hCoche, 'XData', h.X(k) + q(:,1), 'YData', h.Y(k) + q(:,2));
        for w = 1:4
            Rw = Fmax(w,k);  fx = Fxr(w,k);  fy = Fyr(w,k);
            set(hCir(w), 'Vertices', Rw*[cos(th') sin(th')]);
            set(hVec(w), 'XData', [0 -fy], 'YData', [0 fx]);          % Fy positiva = hacia la izquierda
            if kk(w,k) < 0.999, c = rojo; else, c = tinta; end      % en el borde: patina
            set(hPun(w), 'XData', -fy, 'YData', fx, 'MarkerFaceColor', c);
            set(hTxt(w), 'String', sprintf('F_z = %4.0f N   F_x = %+5.0f N', Fz(w,k), fx));
        end
        set(hTit, 'String', sprintf('t = %5.1f s  ·  %3.0f km/h  ·  M_z = %+4.0f N·m', h.t(k), h.vx(k)*3.6, Mz(k)));
        drawnow;
        if strcmpi(ext, '.gif')
            [img, mapa] = rgb2ind(frame2im(getframe(fig)), 128);
            if k == 1, imwrite(img, mapa, archivo, 'gif', 'LoopCount', Inf, 'DelayTime', 1/15);
            else,      imwrite(img, mapa, archivo, 'gif', 'WriteMode', 'append', 'DelayTime', 1/15); end
        elseif strcmpi(ext, '.mp4')
            writeVideo(vid, getframe(fig));
        end
    end
    if strcmpi(ext, '.mp4'), close(vid); end
end

function [centro, borde_izq, borde_der, ancho] = generarNurburgring(archivo, ds)
% GENERARNURBURGRING  Trazado real del Nürburgring (circuito GP, ~5,1 km) a partir del CSV
%   de la base de datos de circuitos de la TU Múnich (TUMFTM/racetrack-database, LGPL-3.0;
%   línea central sacada de OpenStreetMap y suavizada). Columnas del CSV:
%   x [m], y [m], ancho a la derecha [m], ancho a la izquierda [m].
%   Se remuestrea con una spline cerrada cada ds metros (0,5 m, como el E3) para que el planificador y el Pure
%   Pursuit tengan puntos seguidos, como en el circuito del E3.
%     entrada: archivo = 'Nuerburgring.csv' (en la misma carpeta que Simulaciones)
%     salidas: centro = línea central [x y] (la TRAYECTORIA que se le da al coche)
%              borde_izq, borde_der = bordes de la pista [x y]
%              ancho = ancho más estrecho de la pista [m] (para el juez de salidas)
    if nargin < 1, archivo = 'Nuerburgring.csv'; end
    if nargin < 2, ds = 0.5; end                               % separación entre puntos [m]
    try,   D = readmatrix(archivo, 'NumHeaderLines', 1);
    catch, D = dlmread(archivo, ',', 1, 0);  end           % versiones antiguas / Octave
    P = D(:,1:2);  wD = D(:,3);  wI = D(:,4);  n = size(P,1);

    % Spline cerrada: se repiten los puntos 3 veces y se usa la vuelta del medio
    Q = [P; P; P];  W = [wD wI; wD wI; wD wI];
    d = [0; cumsum(hypot(diff(Q(:,1)), diff(Q(:,2))))];
    nP = round((d(2*n+1) - d(n+1))/ds);                        % un punto cada ds metros
    s = linspace(d(n+1), d(2*n+1), nP+1)';  s(end) = [];
    centro = [spline(d, Q(:,1), s), spline(d, Q(:,2), s)];
    wD = interp1(d, W(:,1), s);  wI = interp1(d, W(:,2), s);

    % Bordes a cada lado (perpendicular a la trayectoria)
    dx = gradient(centro(:,1));  dy = gradient(centro(:,2));  Ln = hypot(dx, dy);
    nx = -dy./Ln;  ny = dx./Ln;
    borde_izq = [centro(:,1) + wI.*nx, centro(:,2) + wI.*ny];
    borde_der = [centro(:,1) - wD.*nx, centro(:,2) - wD.*ny];
    ancho = 2*min(min(wD), min(wI));
end

function animar3D(centro, borde_izq, borde_der, H, nombres, colores, coche, iSigue, cada, archivo, lento, vista, tramo)
% ANIMAR3D  La carrera en 3D con la cámara pegada a un coche, como en un videojuego.
%   El circuito (asfalto, líneas blancas, pianos en las curvas, hierba y árboles) y los
%   coches como monoplazas en 3D, con las ruedas delanteras girando con el volante.
%   La cámara sigue al coche iSigue; los demás coches se ven si están cerca.
%   Encima: velocidad, tiempo de vuelta, el Mz que pide el TV y un minimapa con todos.
%   El circuito es plano: el modelo del coche no tiene subidas ni bajadas.
%     H       = historiales de simularE3 (uno por coche);  iSigue = coche que sigue la cámara
%     cada    = fotogramas del historial que se saltan (1 = todos, cada 0,05 s)
%     archivo = '' (no se guarda), 'algo.gif' o 'algo.mp4'
%     lento   = cámara lenta del vídeo (1 = tiempo real, 2 = la mitad de rápido...)
%     vista   = 'persecucion' (detrás y por encima del coche) o 'cenital' (desde arriba,
%               girando con el coche, como los GTA clásicos)
%     tramo   = [t0 t1] trozo de la carrera que se anima [s] ([] = entera)
    if nargin < 10, archivo = ''; end
    if nargin < 11 || isempty(lento), lento = 1; end
    if nargin < 12 || isempty(vista), vista = 'persecucion'; end
    if nargin < 13, tramo = []; end
    p = coche.p;  nC = numel(H);  N = size(centro,1);
    asfalto = [0.30 0.31 0.33];  hierba = [0.33 0.52 0.22];  cielo = [0.55 0.75 0.95];
    rojo = [0.86 0.12 0.15];  blanco = [0.97 0.97 0.97];

    fig = figure('Name','Carrera en 3D', 'Color', cielo, 'Position', [40 40 1280 720], 'Renderer', 'opengl');
    ax = axes('Parent', fig, 'Position', [0 0 1 1], 'Color', 'none');  hold(ax, 'on');
    axis(ax, 'off');

    % ----- Escenario -----
    lim = [min([borde_izq; borde_der]) - 160; max([borde_izq; borde_der]) + 160];
    patch(ax, 'Vertices', [lim(1,1) lim(1,2) -0.05; lim(2,1) lim(1,2) -0.05; lim(2,1) lim(2,2) -0.05; lim(1,1) lim(2,2) -0.05], ...
        'Faces', 1:4, 'FaceColor', hierba, 'EdgeColor', 'none', 'FaceLighting', 'none');
    % asfalto: un cuadrilátero entre cada dos secciones de la pista
    V = [borde_izq zeros(N,1); borde_der zeros(N,1)];
    i1 = (1:N)';  i2 = mod(i1, N) + 1;
    patch(ax, 'Vertices', V, 'Faces', [i1 i2 N+i2 N+i1], 'FaceColor', asfalto, 'EdgeColor', 'none', 'FaceLighting', 'none');
    % líneas blancas de los bordes
    plot3(ax, borde_izq([1:N 1],1), borde_izq([1:N 1],2), 0.02*ones(N+1,1), '-', 'Color', blanco, 'LineWidth', 2);
    plot3(ax, borde_der([1:N 1],1), borde_der([1:N 1],2), 0.02*ones(N+1,1), '-', 'Color', blanco, 'LineWidth', 2);
    % pianos rojos y blancos en las curvas (radio < 80 m), por fuera de los dos bordes
    R = H{1}.plan.R;  enCurva = find(R < 80);
    [Vk, Fk, Ck] = esc3D_pianos(centro, borde_izq, borde_der, enCurva, rojo, blanco);
    if ~isempty(Fk)
        patch(ax, 'Vertices', Vk, 'Faces', Fk, 'FaceVertexCData', Ck, 'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceLighting', 'none');
    end
    % línea de meta a cuadros
    [Vm, Fm, Cm] = esc3D_meta(borde_izq(1,:), borde_der(1,:), centro(2,:) - centro(1,:));
    patch(ax, 'Vertices', Vm, 'Faces', Fm, 'FaceVertexCData', Cm, 'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceLighting', 'none');
    % árboles alrededor (conos verdes), sin pisar la pista
    [Va, Fa, Ca] = esc3D_arboles(centro, borde_izq, borde_der);
    patch(ax, 'Vertices', Va, 'Faces', Fa, 'FaceVertexCData', Ca, 'FaceColor', 'flat', 'EdgeColor', 'none');

    % ----- Coches -----
    [Vc, Fc, Cc, ruedaDel] = esc3D_coche(p);
    for c = 1:nC
        Cc_c = Cc;  esCuerpo = all(Cc == -1, 2);
        Cc_c(esCuerpo, :) = repmat(colores{c}, sum(esCuerpo), 1);
        hCoche(c) = patch(ax, 'Vertices', Vc, 'Faces', Fc, 'FaceVertexCData', Cc_c, 'FaceColor', 'flat', ...
            'EdgeColor', 'none', 'FaceLighting', 'flat');
    end
    light(ax, 'Position', [0.4 0.3 1], 'Style', 'infinite');
    try, material(ax, 'dull'); catch, end

    % ----- Cámara -----
    if strcmpi(vista, 'cenital'), va = 45; else, va = 50; end
    set(ax, 'CameraPosition', [centro(1,:) 30], 'CameraTarget', [centro(1,:) 0], 'CameraViewAngle', va, ...
        'CameraUpVector', [0 0 1], 'Projection', 'perspective');
    set(ax, 'XLim', lim(:,1)', 'YLim', lim(:,2)', 'ZLim', [-1 80], 'DataAspectRatio', [1 1 1]);

    % ----- Marcador (encima de todo) -----
    hud = axes('Parent', fig, 'Position', [0 0 1 1], 'XLim', [0 1], 'YLim', [0 1], 'Visible', 'off');  hold(hud, 'on');
    patch(hud, 'Vertices', [0.015 0.03; 0.40 0.03; 0.40 0.22; 0.015 0.22], 'Faces', 1:4, ...
        'FaceColor', [0.05 0.07 0.12], 'FaceAlpha', 0.65, 'EdgeColor', 'none');
    hVel = text(hud, 0.03, 0.155, '', 'FontSize', 34, 'FontWeight', 'bold', 'Color', 'w');
    text(hud, 0.03, 0.075, nombres{iSigue}, 'FontSize', 13, 'Color', colores{iSigue}, 'FontWeight', 'bold');
    hMz  = text(hud, 0.22, 0.14, '', 'FontSize', 13, 'Color', 'w');
    patch(hud, 'Vertices', [0.015 0.86; 0.40 0.86; 0.40 0.975; 0.015 0.975], 'Faces', 1:4, ...
        'FaceColor', [0.05 0.07 0.12], 'FaceAlpha', 0.65, 'EdgeColor', 'none');
    hTie = text(hud, 0.03, 0.935, '', 'FontSize', 20, 'FontWeight', 'bold', 'Color', 'w');
    hVue = text(hud, 0.03, 0.885, '', 'FontSize', 12, 'Color', [0.85 0.88 0.95]);
    % minimapa
    mapa = axes('Parent', fig, 'Position', [0.79 0.62 0.2 0.36], 'Color', 'none');  hold(mapa, 'on');
    plot(mapa, centro([1:N 1],1), centro([1:N 1],2), '-', 'Color', [0.05 0.07 0.12], 'LineWidth', 6);
    plot(mapa, centro([1:N 1],1), centro([1:N 1],2), '-', 'Color', [0.92 0.92 0.92], 'LineWidth', 2.5);
    for c = 1:nC
        hPun(c) = plot(mapa, NaN, NaN, 'o', 'MarkerSize', 8 + 3*(c == iSigue), 'MarkerFaceColor', colores{c}, 'MarkerEdgeColor', 'k');
    end
    axis(mapa, 'equal');  axis(mapa, 'off');

    % ----- Fotogramas -----
    h0 = H{iSigue};  dtH = h0.t(2) - h0.t(1);
    if isempty(tramo), tramo = [0 h0.t(end)]; end
    ks = find(h0.t >= tramo(1) & h0.t <= tramo(2));  ks = ks(1:cada:end);
    fps = 1/(cada*dtH*lento);
    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.mp4'), vid = VideoWriter(archivo, 'MPEG-4');  vid.FrameRate = fps;  vid.Quality = 95;  open(vid); end
    conTV = ~isempty(strfind(nombres{iSigue}, 'TV'));
    psiC = h0.psi(ks(1));

    for n = 1:numel(ks)
        k = ks(n);  t = h0.t(k);
        for c = 1:nC
            h = H{c};  kk = find(h.t <= t, 1, 'last');  if isempty(kk), kk = 1; end
            V = Vc;
            d = h.delta(kk);  Rd = [cos(d) -sin(d); sin(d) cos(d)];          % ruedas delanteras giradas
            for w = 1:2
                idx = ruedaDel{w};  c0 = mean(V(idx,1:2), 1);
                V(idx,1:2) = (V(idx,1:2) - c0)*Rd' + c0;
            end
            ps = h.psi(kk);  Rz = [cos(ps) -sin(ps); sin(ps) cos(ps)];
            V(:,1:2) = V(:,1:2)*Rz' + [h.X(kk) h.Y(kk)];
            set(hCoche(c), 'Vertices', V);
            set(hPun(c), 'XData', h.X(kk), 'YData', h.Y(kk));
        end

        % cámara: sigue al coche con un pequeño retraso en el giro (más suave)
        X = h0.X(k);  Y = h0.Y(k);  ps = h0.psi(k);
        psiC = psiC + atan2(sin(ps - psiC), cos(ps - psiC))*(1 - exp(-cada*dtH/0.25));
        f = [cos(psiC) sin(psiC) 0];
        if strcmpi(vista, 'cenital')
            set(ax, 'CameraPosition', [X Y 38], 'CameraTarget', [X Y 0], 'CameraUpVector', f);
        else
            set(ax, 'CameraPosition', [X Y 0] - 6.5*f + [0 0 3.4], 'CameraTarget', [X Y 0] + 5*f + [0 0 0.3]);
        end

        % marcador
        set(hVel, 'String', sprintf('%3.0f km/h', h0.vx(k)*3.6));
        set(hTie, 'String', sprintf('%d:%05.2f', floor(t/60), mod(t, 60)));
        set(hVue, 'String', sprintf('Nürburgring GP · vuelta %d · %.1f km', h0.vuelta(k), h0.s(k)*sum(h0.plan.ds)/N/1000));
        if conTV
            zk = [X; Y; ps; h0.vx(k); h0.vy(k); h0.r(k)];
            Mz = coche.controlTV(zk, [0; h0.delta(k)], p);
            if Mz > 5, lado = 'empuja más la derecha'; elseif Mz < -5, lado = 'empuja más la izquierda'; else, lado = 'no pide nada'; end
            set(hMz, 'String', sprintf('TV  M_z = %+4.0f N·m\n%s', Mz, lado));
        end
        drawnow;
        if strcmpi(ext, '.mp4'), writeVideo(vid, getframe(fig)); else, guardarFotograma(fig, archivo, n == 1, fps); end
    end
    if strcmpi(ext, '.mp4'), close(vid); end
end

% ===================== Piezas del escenario =====================

function [V, F, C] = esc3D_pianos(centro, bI, bD, idx, rojo, blanco)
% Pianos de 1,2 m por fuera de los dos bordes en los puntos de curva, rojo y blanco alternos
    N = size(centro,1);  V = [];  F = [];  C = [];
    for lado = 1:2
        if lado == 1, B = bI; else, B = bD; end
        u = B - centro;  u = u./hypot(u(:,1), u(:,2));          % hacia fuera
        for i = idx(:)'
            j = mod(i, N) + 1;
            q = [B(i,:); B(j,:); B(j,:) + 1.2*u(j,:); B(i,:) + 1.2*u(i,:)];
            n0 = size(V,1);
            V = [V; q 0.01*ones(4,1)];  F = [F; n0 + (1:4)];
            if mod(i, 2), C = [C; rojo]; else, C = [C; blanco]; end
        end
    end
end

function [V, F, C] = esc3D_meta(pI, pD, dir)
% Línea de meta a cuadros blancos y negros, de borde a borde
    n = 10;  dir = dir/norm(dir)*0.8;  V = [];  F = [];  C = [];
    for fila = 0:1
        for i = 0:n-1
            a = pI + (pD - pI)*i/n + dir*fila;  b = pI + (pD - pI)*(i+1)/n + dir*fila;
            q = [a; b; b + dir; a + dir];
            n0 = size(V,1);  V = [V; q 0.015*ones(4,1)];  F = [F; n0 + (1:4)];
            if mod(i + fila, 2), C = [C; 0.05 0.05 0.05]; else, C = [C; 0.97 0.97 0.97]; end
        end
    end
end

function [V, F, C] = esc3D_arboles(centro, bI, bD)
% Árboles como conos verdes, entre 8 y 45 m fuera de la pista (siempre los mismos)
    try, rng(3); catch, rand('seed', 3); end
    N = size(centro,1);  nA = 700;  V = [];  F = [];  C = [];
    bordes = [bI(1:4:end,:); bD(1:4:end,:)];
    for a = 1:nA
        i = randi(N);
        if rand < 0.5, B = bI(i,:); else, B = bD(i,:); end
        u = B - centro(i,:);  u = u/norm(u);
        pos = B + (8 + 37*rand)*u;
        if min(hypot(bordes(:,1) - pos(1), bordes(:,2) - pos(2))) < 6, continue; end   % no encima de otra parte
        r = 1.6 + 1.2*rand;  alto = 6 + 6*rand;
        ang = (0:5)'*pi/3;
        n0 = size(V,1);
        V = [V; pos(1) pos(2) alto; pos(1) + r*cos(ang), pos(2) + r*sin(ang), 1.2*ones(6,1)];
        F = [F; n0 + [ones(6,1), (2:7)', [3:7 2]']];
        verde = [0.10 0.30 0.12] + 0.08*rand;
        C = [C; repmat(verde, 6, 1)];
    end
end

function [V, F, C, ruedaDel] = esc3D_coche(p)
% Monoplaza FSD con cajas: chasis, morro, pontones, alerones, piloto y 4 ruedas.
%   Ejes: x hacia delante desde el CG, y a la izquierda, z hacia arriba [m].
%   El color -1 marca las piezas que se pintan del color de cada coche.
    ld = p.ld;  lt = p.lt;  tw = p.distruedas;  rR = 0.25;  aR = 0.22;
    piezas = { ...
        % [x0 x1 y0 y1 z0 z1]                         color
        [-lt-0.25  ld+0.10  -0.28  0.28  0.10  0.48],  -1*[1 1 1];        % chasis
        [ ld+0.10  ld+0.75  -0.16  0.16  0.12  0.36],  -1*[1 1 1];        % morro
        [-0.55     0.45     -0.62 -0.28  0.10  0.40],  -1*[1 1 1];        % pontón dcho.
        [-0.55     0.45      0.28  0.62  0.10  0.40],  -1*[1 1 1];        % pontón izdo.
        [ ld+0.45  ld+0.85  -0.75  0.75  0.04  0.10],  [0.08 0.08 0.10];  % alerón delantero
        [-lt-0.55 -lt-0.15  -0.55  0.55  0.88  1.02],  [0.08 0.08 0.10];  % alerón trasero
        [-lt-0.40 -lt-0.30  -0.40 -0.34  0.40  0.88],  [0.08 0.08 0.10];  % soporte
        [-lt-0.40 -lt-0.30   0.34  0.40  0.40  0.88],  [0.08 0.08 0.10];  % soporte
        [-0.35    -0.10     -0.13  0.13  0.48  0.72],  [0.95 0.95 0.95];  % casco
        [-0.60    -0.50     -0.25  0.25  0.48  0.80],  [0.12 0.12 0.14]}; % arco
    ruedas = [ld tw/2; ld -tw/2; -lt tw/2; -lt -tw/2];
    V = [];  F = [];  C = [];  ruedaDel = cell(1,2);
    for i = 1:size(piezas,1)
        [V, F, C] = esc3D_caja(V, F, C, piezas{i,1}, piezas{i,2});
    end
    for w = 1:4
        n0 = size(V,1);
        b = [ruedas(w,1)-rR ruedas(w,1)+rR ruedas(w,2)-aR/2 ruedas(w,2)+aR/2 0 2*rR];
        [V, F, C] = esc3D_caja(V, F, C, b, [0.04 0.04 0.05]);
        if w <= 2, ruedaDel{w} = n0 + (1:8); end
    end
end

function [V, F, C] = esc3D_caja(V, F, C, b, col)
% Añade una caja [x0 x1 y0 y1 z0 z1] con 6 caras del color col
    [x, y, z] = ndgrid(b(1:2), b(3:4), b(5:6));
    n0 = size(V,1);
    V = [V; x(:) y(:) z(:)];
    caras = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
    F = [F; n0 + caras];
    C = [C; repmat(col, 6, 1)];
end

function hist = simularE4(z0, p, esc, dt, modelo, coche)
% SIMULARE4  Seguimiento de un líder con ACC (P3), con el modelo que elijamos.
    N = round(esc.Tmax/dt);  z = z0;
    Xl = esc.lead_X0;
    mem.Fx_prev = 0;
    hist.t = zeros(1,N); hist.vx = zeros(1,N); hist.vl = zeros(1,N);
    hist.Xe = zeros(1,N); hist.Xl = zeros(1,N); hist.gap = zeros(1,N);
    hist.d_des = zeros(1,N); hist.Fx = zeros(1,N);
    for k = 1:N
        t = (k-1)*dt;
        Vl = liderVel(t);  Xl = Xl + Vl*dt;
        est.X = z(1);  est.vx = z(4);
        ref.v_set = p.v_set;  ref.lead_X = Xl;  ref.lead_vx = Vl;
        [Fx, mem] = coche.controlACC(est, ref, p, mem);
        z = modelo(z, [Fx; 0], p, dt);                  % recta: delta = 0
        hist.t(k) = t; hist.vx(k) = z(4); hist.vl(k) = Vl;
        hist.Xe(k) = z(1); hist.Xl(k) = Xl; hist.gap(k) = Xl - z(1);
        hist.d_des(k) = p.d0 + p.h*z(4); hist.Fx(k) = Fx;
    end
end

function Vl = liderVel(t)
% LIDERVEL  Perfil de velocidad del líder (P3): acelera, crucero, frena.
    v_cru = 18;
    if t < 8
        Vl = min(v_cru, 2.5*t);
    elseif t < 14
        Vl = v_cru;
    else
        Vl = max(8, v_cru - 3*(t-14));
    end
end

function [centro, cono_izq, cono_der] = generarPista(ancho)
% GENERARPISTA  Pista de autocross de la P4/P5 (la del profesor, tal cual).
    N = 240;  s = linspace(0, 2*pi, N+1)';  s(end) = [];
    a = 40;  b = 26;
    xc = a*cos(s);
    yc = b*sin(s) + 6*sin(2*s);
    centro = [xc, yc];
    dx = gradient(xc);  dy = gradient(yc);
    Ln = hypot(dx, dy);  nx = -dy./Ln;  ny = dx./Ln;
    cono_izq = [xc + (ancho/2)*nx, yc + (ancho/2)*ny];
    cono_der = [xc - (ancho/2)*nx, yc - (ancho/2)*ny];
end

function med = sensores(z, u, p, k)
% SENSORES  Lo que miden los sensores a partir del coche real (P5):
%   IMU (aceleración y giro) con ruido en cada paso, GPS con ruido a 20 Hz,
%   salvo durante un apagón (p.gps_corte).
    vx = z(4);  vy = z(5);  r = z(6);  Fx = u(1);
    Fx_max = (p.mu_d*p.lt + p.mu_t*p.ld)*p.m*p.g/(p.ld + p.lt);
    Fx = max(min(Fx, Fx_max), -Fx_max);
    Faero = 0.5*p.rho*p.Cd*p.Af*vx^2;  Frod = p.fr*p.m*p.g*cos(p.theta);  Fpend = p.m*p.g*sin(p.theta);
    ax_true = (Fx - Faero - sign(vx)*Frod - Fpend)/p.m + vy*r;

    % IMU
    med.acc  = ax_true + p.acc_sigma*randn;
    med.gyro = r + p.gyro_bias + p.gyro_sigma*randn;

    % GPS (1 de cada p.gps_cada pasos), salvo durante un apagón
    t = (k-1)*p.dt;
    en_corte = ~isempty(p.gps_corte) && t >= p.gps_corte(1) && t <= p.gps_corte(2);
    med.hay_gps = (mod(k-1, p.gps_cada) == 0) && ~en_corte;
    if med.hay_gps
        med.gps_X = z(1) + p.gps_sigma*randn;
        med.gps_Y = z(2) + p.gps_sigma*randn;
    else
        med.gps_X = NaN;  med.gps_Y = NaN;
    end
end

function hist = simularE4b(p, ctrl, centro, obst, dt, tipo, coche)
% SIMULARE4B  Parada de emergencia (P5): el coche recorre la pista viendo solo lo que
%   le dicen los sensores (GPS + IMU -> EKF) y frena a fondo si el TTC baja del umbral.
%     tipo = 'bici', '4R' o 'TV'.  En el TV, controlTV usa el estado ESTIMADO
%     (el giro r es el del giróscopo, con ruido).
    plan = coche.perfil(centro, ctrl, p);                    % velocidad planificada
    dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
    z = [centro(1,1); centro(1,2); dir0; 0.5*plan.v(1); 0; 0];

    % Memorias de cada módulo (como en la P5)
    mem_e.xh = z(1:4);  mem_e.P = diag([1 1 0.2 1]);         % EKF
    mem_l.Fx_prev = 0;                                       % longitudinal (jerk)
    mem_a.idx = 1;                                           % lateral (por dónde voy)
    mem_s.latched = false;                                   % emergencia (cerrojo)
    mem_tv.Mz = 0;                                           % filtro del TV
    u = [0; 0];

    Nmax = 40000;  k_fin = Nmax;
    hist.t = nan(1,Nmax); hist.X = nan(1,Nmax); hist.Y = nan(1,Nmax); hist.vx = nan(1,Nmax);
    hist.Xh = nan(1,Nmax); hist.Yh = nan(1,Nmax); hist.d_obs = nan(1,Nmax);
    hist.stop = false(1,Nmax); hist.Mz = zeros(1,Nmax);
    for k = 1:Nmax
        med = sensores(z, u, p, k);                                  % (1) sensores
        [est, mem_e] = coche.estimador(med, u, p, mem_e, dt);        % (2) EKF
        ref.v_set = plan.v(mem_a.idx);                               % (3) longitudinal: ACC con
        ref.lead_X = est.X + 1e6;  ref.lead_vx = ref.v_set;          %     la velocidad planificada
        [Fx, mem_l] = coche.controlACC(est, ref, p, mem_l);
        [delta, mem_a] = coche.lateral(est, centro, p, mem_a);       % (4) lateral: Pure Pursuit
        [stop, mem_s]  = coche.emergencia(est, obst, p, mem_s);      % (5) emergencia: TTC
        if stop, Fx = -p.Fx_brake_max; end
        u = [Fx; delta];
        switch tipo                                                  % (6) el coche real
            case 'bici', z = pasoDinamico(z, u, p, dt);  Mz = 0;
            case '4R',   z = coche.paso(z, u, p, dt);    Mz = 0;
            case 'TV'
                Mz = coche.controlTV(coche.vector(est), u, p);       % TV con el estado ESTIMADO
                if p.tau_tv > 0, [Mz, mem_tv] = coche.filtroTV(Mz, mem_tv, p, dt); end   % filtro
                z  = coche.paso(z, [u; Mz], p, dt);
        end
        hist.t(k) = (k-1)*dt;  hist.X(k) = z(1);  hist.Y(k) = z(2);  hist.vx(k) = z(4);
        hist.Xh(k) = est.X;  hist.Yh(k) = est.Y;  hist.Mz(k) = Mz;
        hist.d_obs(k) = hypot(z(1)-obst.X, z(2)-obst.Y);  hist.stop(k) = stop;
        if stop && z(4) < 0.1 && k > 50, k_fin = k; break; end
    end
    f = 1:k_fin;
    for c = {'t','X','Y','vx','Xh','Yh','d_obs','stop','Mz'}, hist.(c{1}) = hist.(c{1})(f); end
end

function guardarFotograma(fig, archivo, primero, fps)
% GUARDARFOTOGRAMA  Añade la figura como fotograma a un .gif (si archivo acaba en .gif).
%   Lo usan las animaciones de las pruebas. El .mp4 lo escribe cada animación con VideoWriter.
    [~, ~, ext] = fileparts(archivo);
    if ~strcmpi(ext, '.gif'), return; end
    [img, mapa] = rgb2ind(frame2im(getframe(fig)), 128);
    if primero
        imwrite(img, mapa, archivo, 'gif', 'LoopCount', Inf, 'DelayTime', 1/fps);
    else
        imwrite(img, mapa, archivo, 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
    end
end
