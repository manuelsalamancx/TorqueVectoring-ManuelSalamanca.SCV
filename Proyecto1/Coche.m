function coche = Coche()
% COCHE  Mi monoplaza FSD: parámetros + todos sus módulos en un solo archivo.
%   Sistemas de Control de Vehículos · Proyecto final
%   Manuel José Salamanca Tejada · Universidad de Málaga · 2026/27
%
%   Un motor en cada rueda + vectorización de par (torque vectoring, TV).
%
%   Uso (desde cualquier script o .mlx):
%       coche = Coche();                       % carga parámetros y módulos
%       p = coche.p;  ctrl = coche.ctrl;
%       z = coche.modeloTV(z, [Fx; delta], p, dt);
%
%   Notación:  z = [X; Y; psi; vx; vy; r]   estado
%              u = [Fx; delta]  o  [Fx; delta; Mz]   mando
%   Todos los modelos tienen la forma  z_next = modelo(z, u, p, dt).

    % =====================================================================
    % 1 · PARÁMETROS DEL VEHÍCULO
    % =====================================================================
    p = struct();

    % --- P1 · Dinámica longitudinal ---
    p.m    = 230;      % masa [kg]
    p.g    = 9.81;     % gravedad [m/s^2]
    p.rho  = 1.225;    % densidad del aire [kg/m^3]
    p.Cd   = 1.0;      % coef. aerodinámico
    p.Af   = 1.1;      % área frontal [m^2]
    p.fr   = 0.022;    % coef. de resistencia a la rodadura
    p.Fx_drive_max = 2500;   % fuerza motriz máxima TOTAL [N] (suma de los 4 motores)
    p.Fx_brake_max = 5000;   % fuerza de frenado máxima TOTAL [N]
    p.theta = 0;             % inclinación de la calzada [rad]

    % --- P2 · Dinámica lateral ---
    p.ld   = 0.765;    % distancia CG - eje delantero [m]
    p.lt   = 0.765;    % distancia CG - eje trasero [m]
    p.Iz   = 130;      % inercia de guiñada [kg·m^2]
    p.Cad  = 35000;    % rigidez de deriva del EJE delantero [N/rad]
    p.Cat  = 50000;    % rigidez de deriva del EJE trasero [N/rad] -> subvirador
    p.mu_t = 1.5;            % rozamiento neumático trasero
    p.mu_d = 0.95*p.mu_t;    % rozamiento neumático delantero

    % --- P3 · ACC ---
    p.d0 = 6;          % distancia mínima de parada [m]
    p.h  = 1.5;        % headway del ACC [s]  (ojo: NO es la altura del CG)
    p.Kv = 1.5;        % ganancia modo velocidad
    p.Kg = 0.4;        % ganancia modo distancia
    p.Kd = 1.0;        % ganancia derivativa sobre velocidad relativa
    p.jerk_max = 30;   % sobreaceleración máxima [m/s^3]
    p.v_set = 25;      % velocidad de crucero deseada [m/s]
    p.dt = 0.002;      % paso de simulación del ACC [s]

    % --- P4 · Pure Pursuit (seguimiento del camino) ---
    p.Ld0 = 2.0;        % distancia mínima de anticipación [m]
    p.kLd = 0.3;        % cuánto crece Ld con la velocidad [s]
    p.delta_max = 0.5;  % giro máximo del volante [rad]
    p.ventana = 40;     % puntos por delante en los que se busca dónde está el coche

    % --- P5 · Sensores, estimador (EKF) y frenada de emergencia (TTC) ---
    p.gps_sigma  = 0.5;    % ruido de posición del GPS [m]
    p.acc_sigma  = 0.2;    % ruido del acelerómetro [m/s^2]
    p.gyro_sigma = 0.01;   % ruido del giróscopo [rad/s]
    p.gps_cada   = 25;     % el GPS llega 1 de cada 25 pasos (20 Hz)
    p.gps_corte  = [];     % [t_ini t_fin] de un apagón de GPS (túnel); [] = sin corte
    p.gyro_bias  = 0;      % sesgo del giróscopo [rad/s]
    p.Q = diag([0.02, 0.02, 0.005, 0.10].^2);   % EKF: ruido del proceso
    p.R = diag([p.gps_sigma, p.gps_sigma].^2);  % EKF: ruido de medida (GPS)
    p.ttc_umbral = 2.0;    % frenada de emergencia si el tiempo hasta el choque < 2 s

    % --- Modelo de 4 ruedas ---
    p.distruedas   = 1.2;                % ancho de vía [m]
    p.h_cg         = 0.3;                % altura del CG [m]
    p.Fx_motor_max = p.Fx_drive_max/2;   % tracción máxima de cada motor [N]
    p.Fx_regen_max = p.Fx_brake_max/2;   % frenada máxima de cada rueda [N]

    % --- Controlador de vectorización (TV) ---
    p.Kr     = 50000;  % ganancia proporcional [N·m/(rad/s)]
    p.Mz_max = 600;    % momento máximo que se puede pedir [N·m]
    p.tau_tv = 0.05;   % filtro del TV: constante de tiempo [s] (suaviza el ruido de los sensores)

    % =====================================================================
    % 2 · CONTROLADORES (ajustes)
    % =====================================================================
    ctrl = struct();
    ctrl.Kp = 800;           % control de velocidad: ganancia proporcional
    ctrl.Ki = 200;           % control de velocidad: ganancia integral
    ctrl.v_cru = 40;         % velocidad máxima en recta [m/s] (a tope)
    ctrl.caja_cuenta = true; % E1: true = tiene que parar dentro de la caja (normativa)
    ctrl.margen = 1;         % E1: metros de seguridad antes del final de la caja [m]
    ctrl.k_agres = 0.95;     % agresividad del planificador: 1 = al límite del agarre

    % =====================================================================
    % 3 · LO QUE ENTREGA EL ARCHIVO
    % =====================================================================
    coche.nombre = '4 ruedas + TV';
    coche.p      = p;
    coche.ctrl   = ctrl;

    % Modelos (z_next = modelo(z, u, p, dt))
    coche.modelo4R = @pasoDinamico4R;                                                  % sin TV
    coche.modeloTV = @(z,u,p,dt) pasoDinamico4R(z, [u(1); u(2); controlTV(z,u,p)], p, dt); % con TV

    % Módulos sueltos
    coche.paso        = @pasoDinamico4R;
    coche.controlTV   = @controlTV;
    coche.filtroTV    = @filtroTV;
    coche.controlPI   = @controlPI;
    coche.controlACC  = @controlACC;
    coche.planificar  = @planificarVelocidad;
    coche.perfil      = @perfilVelocidad;
    coche.lateral     = @controlLateral;
    coche.estimador   = @estimadorEstado;
    coche.emergencia  = @frenadoEmergencia;
    coche.estado      = @zAest;
    coche.vector      = @estAz;
end


% =========================================================================
% MODELO DEL COCHE
% =========================================================================
function z_next = pasoDinamico4R(z, u, p, dt)
% PASODINAMICO4R  Modelo dinámico de 4 ruedas con un motor en cada rueda.
%   Avanza el coche un instante dt. Por fuera es igual que la bici (pasoDinamico):
%     entradas:  z  = [X; Y; psi; vx; vy; r]   estado actual
%                u  = [Fx; delta]  o  [Fx; delta; Mz]
%                     Fx    = empuje total pedido por el controlador de velocidad [N]
%                     delta = ángulo del volante [rad]
%                     Mz    = momento de vectorización pedido por controlTV [N·m] (0 si no se da)
%                p  = parámetros del vehículo,   dt = paso de tiempo [s]
%     salida:    z_next = estado un instante dt después
%   Todos los vectores de 4 elementos siguen el orden [DI; DD; TI; TD]
%   (D = delantera, T = trasera, I = izquierda, D = derecha).

    % ===== 1) Entradas y estado =====
    Fx = u(1);  delta = u(2);                    % empuje total y ángulo del volante
    Mz = 0;  if numel(u) >= 3, Mz = u(3); end    % momento de vectorización (0 = sin TV)
    X  = z(1);  Y  = z(2);  psi = z(3);          % posición y rumbo
    vx = z(4);  vy = z(5);  r   = z(6);          % velocidad hacia delante, de lado (cangrejeo) y de giro
    L  = p.ld + p.lt;                            % batalla: distancia entre ejes [m]
    vx_c = max(vx, 1.0);                         % velocidad corregida para no dividir por 0

    % ===== 2) Posición de cada rueda respecto al CG [m] =====
    Xw = [ p.ld;            p.ld;           -p.lt;            -p.lt          ];   % + delante, - detrás
    Yw = [ p.distruedas/2; -p.distruedas/2;  p.distruedas/2;  -p.distruedas/2 ];  % + izquierda, - derecha

    % ===== 3) Resistencias (P1) =====
    Ra = 0.5*p.rho*p.Cd*p.Af*vx^2;               % aerodinámica
    Rr = p.fr*p.m*p.g*cos(p.theta);              % rodadura
    Rg = p.m*p.g*sin(p.theta);                   % pendiente

    % ===== 4) Peso de cada rueda (Fz) =====
    % 4a) Coche parado: el peso se reparte según la posición del CG (sumatorio de momentos)
    Fz_estatica = ((p.m*p.g)/(2*L))*[p.lt; p.lt; p.ld; p.ld];

    % 4b) Aceleraciones ESTIMADAS: las reales salen al final con las fuerzas de las ruedas,
    %     que aún no conocemos, así que las aproximamos con lo que ya sabemos.
    Fx_lim = ((p.mu_d + p.mu_t)/2)*p.m*p.g;      % lo máximo que el agarre deja acelerar o frenar [N]
    ax_est = (max(min(Fx, Fx_lim), -Fx_lim) - Ra - sign(vx)*Rr - Rg)/p.m;  % lo que pide el motor, recortado al agarre
    ay_est = vx*r;                               % centrípeta (curva estable)

    % 4c) Transferencias de peso (sumatorio de momentos con la inercia en el CG, a altura h_cg)
    IncF_ac  = ((p.m*ax_est*p.h_cg)/(2*L))            * [-1; -1;  1;  1];   % al acelerar, el peso se va atrás
    IncF_gir = ((p.m*ay_est*p.h_cg)/(2*p.distruedas)) * [-1;  1; -1;  1];   % en curva a la izq., se va a la dcha

    % 4d) Peso total de cada rueda. Si sale negativo, la rueda está en el aire: se pone a 0
    Fz = max(Fz_estatica + IncF_ac + IncF_gir, 0);

    % ===== 5) Deriva de cada rueda (alpha) =====
    % Al girar, cada rueda va a una velocidad distinta: la de fuera más rápido,
    % el morro barre hacia dentro y la cola hacia fuera.
    vruedas_x = vx_c - r*Yw;                     % velocidad hacia delante de cada rueda [m/s]
    vruedas_y = vy + r*Xw;                       % velocidad de lado de cada rueda [m/s]
    delta4    = [delta; delta; 0; 0];            % hacia dónde apunta cada rueda (las traseras no giran)
    alpha4    = delta4 - vruedas_y./vruedas_x;   % deriva = hacia dónde apunta - hacia dónde va [rad]

    % ===== 6) Fuerza lateral de cada rueda (neumático lineal, como un muelle) =====
    % Cad y Cat son de todo el eje: cada rueda lleva la mitad
    Ca4 = 0.5*[p.Cad; p.Cad; p.Cat; p.Cat];      % rigidez de deriva de cada rueda [N/rad]
    Fy4 = Ca4.*alpha4;                           % fuerza lateral que pide cada rueda [N]

    % ===== 7) Fuerza longitudinal de cada rueda: reparto según agarre + vectorización =====
    % 7a) Agarre que le queda a cada rueda para empujar, después de lo que gasta en girar
    %     (Pitágoras en el círculo). Si ya lo gasta todo en girar, le queda 0.
    mu4     = [p.mu_d; p.mu_d; p.mu_t; p.mu_t];          % adherencia de cada rueda
    Fxdisp4 = sqrt(max((mu4.*Fz).^2 - Fy4.^2, 0));        % agarre libre para empujar [N]

    % 7b) Reparto: cada rueda pone una parte del total proporcional a lo que le queda.
    %     Los cuatro w suman 1, así que el empuje total no cambia. En recta sale
    %     proporcional al peso de cada rueda (como el antiguo reparto por ejes).
    w4 = Fxdisp4./max(sum(Fxdisp4), 1e-6);                % parte del empuje de cada rueda

    % 7c) Vectorización: el controlador pide Mz y lo convertimos en más empuje
    %     fuera (+) y menos dentro (-). Mz = 2*tw*IncFruedas. El total no cambia.
    %     Se utiliza para que el coche no subvire.
    IncFruedas = Mz/(2*p.distruedas);                     % empuje extra de cada rueda [N]

    % Empuje final de cada rueda: reparto según agarre + vectorización
    Fx4 = Fx*w4 + IncFruedas*[-1; 1; -1; 1];

    % 7d) Límite de cada motor (tracción) y de cada rueda (frenada)
    Fx4 = max(min(Fx4, p.Fx_motor_max), -p.Fx_regen_max);

    % ===== 8) Círculo de fricción de cada rueda: Fx^2 + Fy^2 <= (mu*Fz)^2 =====
    % Si lo que pide una rueda se sale del círculo, patina: se encogen Fx y Fy
    % en la misma proporción hasta el borde. Si cabe, no se toca (k = 1).
    Fmax4 = mu4.*Fz;                             % radio del círculo de cada rueda [N]
    Ftot4 = sqrt(Fx4.^2 + Fy4.^2);               % fuerza total que pide cada rueda [N]
    k4    = min(1, Fmax4./max(Ftot4, 1e-6));     % factor de recorte (1 = cabe)
    Fx4   = k4.*Fx4;                             % fuerzas que la rueda consigue de verdad
    Fy4   = k4.*Fy4;

    % ===== 9) Ecuaciones del movimiento (Newton con las 4 ruedas) =====
    ax = (sum(Fx4) - Ra - sign(vx)*Rr - Rg)/p.m + vy*r;    % hacia delante
    ay = sum(Fy4)/p.m - vx*r;                              % de lado
    dr = (sum(Xw.*Fy4) - sum(Yw.*Fx4))/p.Iz;               % giro: laterales + vectorización

    % ===== 10) Integración (Euler) =====
    vx_next  = max(vx + ax*dt, 0);
    vy_next  = vy + ay*dt;
    r_next   = r + dr*dt;
    X_next   = X + (vx*cos(psi) - vy*sin(psi))*dt;
    Y_next   = Y + (vx*sin(psi) + vy*cos(psi))*dt;
    psi_next = psi + r*dt;
    z_next   = [X_next; Y_next; psi_next; vx_next; vy_next; r_next];
end


% =========================================================================
% VECTORIZACIÓN DE PAR
% =========================================================================
function Mz = controlTV(z, u, p)
% CONTROLTV  Vectorización de par: control proporcional de la velocidad de giro.
%   Compara cuánto gira el coche (r) con cuánto debería girar según el
%   volante (r_ref) y pide un momento Mz para corregir la diferencia.
%     entradas: z = estado [X; Y; psi; vx; vy; r],  u = [Fx; delta],  p = parámetros
%     salida:   Mz = momento de vectorización [N·m]

    % ===== 1) Datos que necesitamos =====
    vx    = max(z(4), 1);        % velocidad hacia delante (con protección para no dividir entre 0)
    r     = z(6);                % velocidad de giro real
    delta = u(2);                % ángulo del volante
    L     = p.ld + p.lt;         % batalla

    % ===== 2) Referencia: cuánto debería girar según el volante =====
    r_ref = (vx*tan(delta))/L;

    % ===== 3) Límite 1: no pedir un giro imposible (a_y = vx*r <= mu*g) =====
    r_lim = (p.mu_t*p.g)/vx;
    r_ref = max(min(r_ref, r_lim), -r_lim);

    % ===== 4) Ley de control proporcional =====
    Mz = p.Kr*(r_ref - r);

    % ===== 5) Límite 2: no pedir más momento del tope =====
    Mz = max(min(Mz, p.Mz_max), -p.Mz_max);
end


function [Mz, mem] = filtroTV(Mz_pedido, mem, p, dt)
% FILTROTV  Filtro paso bajo de primer orden para el momento del TV.
%   Con sensores reales, el giro (giróscopo) y el volante (Pure Pursuit sobre el
%   estado estimado) llegan con ruido, y Kr lo amplifica: los motores cambiarían
%   el par cientos de N·m cada 2 ms. El filtro deja pasar los cambios lentos (las
%   curvas) y quita los rápidos (el ruido):
%       Mz <- Mz + (dt/tau)*(Mz_pedido - Mz)
%     mem.Mz = último momento filtrado (empieza en 0)
    if ~isfield(mem, 'Mz'), mem.Mz = 0; end
    mem.Mz = mem.Mz + (dt/p.tau_tv)*(Mz_pedido - mem.Mz);
    Mz = mem.Mz;
end


% =========================================================================
% CONTROL LONGITUDINAL
% =========================================================================
function [Fx, e_int] = controlPI(v_ref, a_ref, vx, e_int, dt, ctrl, p)
% CONTROLPI  Controlador de velocidad: feedforward + PI, con saturación y anti-windup.
%   a_ref = aceleración que pide el perfil (0 si la velocidad objetivo es constante,
%   y entonces se comporta como un PI normal).

    % 1) Error de velocidad
    e = v_ref - vx;

    % 2) Feedforward: la fuerza que hace falta "sin pensar" (aceleración + aire + rodadura)
    Fx_ff = p.m*a_ref + 0.5*p.rho*p.Cd*p.Af*vx^2 + sign(vx)*p.fr*p.m*p.g;

    % 3) Anti-windup: ¿qué Fx saldría si integro este paso?
    e_int_nuevo = e_int + e*dt;
    Fx_prueba   = Fx_ff + ctrl.Kp*e + ctrl.Ki*e_int_nuevo;

    %    Solo integro si el motor no está al tope; si lo está, no sirve de nada
    %    y solo acumularía error
    if Fx_prueba < p.Fx_drive_max && Fx_prueba > -p.Fx_brake_max
        e_int = e_int_nuevo;
    end

    % 4) Ley de control: feedforward + PI
    Fx = Fx_ff + ctrl.Kp*e + ctrl.Ki*e_int;

    % 5) Saturación: lo que de verdad pueden dar los motores y los frenos
    Fx = min(max(Fx, -p.Fx_brake_max), p.Fx_drive_max);
end

function [Fx, mem] = controlACC(est, ref, p, mem)
% CONTROLACC  ACC con intervalo de tiempo constante (P3).
    vx = est.vx;
    d_des = p.d0 + p.h*vx;                         % distancia deseada
    e_gap = (ref.lead_X - est.X) - d_des;          % error de separación
    a_vel = p.Kv*(ref.v_set - vx);                 % modo velocidad
    a_gap = p.Kg*e_gap + p.Kd*(ref.lead_vx - vx);  % modo distancia
    a_des = min(a_vel, a_gap);                     % el más conservador
    Fx = p.m*a_des + 0.5*p.rho*p.Cd*p.Af*vx^2 + sign(vx)*p.fr*p.m*p.g;   % feedforward
    Fx = min(max(Fx, -p.Fx_brake_max), p.Fx_drive_max);
    dFx = p.jerk_max*p.m*p.dt;                     % límite de jerk
    Fx = mem.Fx_prev + max(min(Fx - mem.Fx_prev, dFx), -dFx);
    mem.Fx_prev = Fx;
end


% =========================================================================
% PLANIFICACIÓN
% =========================================================================
function v = planificarVelocidad(R, ctrl, p)
% PLANIFICARVELOCIDAD  Velocidad máxima para tomar una curva de radio R sin derrapar.
%   Sale de a_y = v^2/R <= k*mu*g   ->   v = sqrt(k*mu*g*R)
%     entradas: R = radio de la curva [m], ctrl.k_agres = agresividad (0-1), p = parámetros
%     salida:   v = velocidad objetivo [m/s]
    mu = min(p.mu_d, p.mu_t);                  % manda el eje con MENOS agarre
    v  = sqrt(ctrl.k_agres*mu*p.g*abs(R));     % abs: da igual si la curva es a izq. o dcha.
    v  = min(v, ctrl.v_cru);                   % en rectas (R enorme) no pasar de la velocidad máxima
end


function plan = perfilVelocidad(path, ctrl, p)
% PERFILVELOCIDAD  Velocidad objetivo en cada punto de un circuito cerrado (planificación).
%   1) En cada punto, la máxima que deja la curva:     v = sqrt(k*mu*g*R)
%   2) Frenar ANTES de las curvas y acelerar al salir, con lo que queda del círculo
%      de fricción después de girar:                   a_x = sqrt((k*mu*g)^2 - (v^2/R)^2)
%     entradas: path = línea central [x y] (N x 2, cerrada), ctrl.k_agres, ctrl.v_cru, p
%     salida:   plan.v = velocidad objetivo [m/s], plan.R = radio [m], plan.ds = distancia al siguiente [m]
    N  = size(path,1);
    P0 = circshift(path, 1);  P2 = circshift(path, -1);       % punto anterior y siguiente

    % Radio de la curva en cada punto: círculo que pasa por anterior, actual y siguiente
    %   R = a*b*c / (4*área)   (área del triángulo con producto vectorial)
    la = hypot(path(:,1)-P0(:,1), path(:,2)-P0(:,2));
    lb = hypot(P2(:,1)-path(:,1), P2(:,2)-path(:,2));
    lc = hypot(P2(:,1)-P0(:,1),   P2(:,2)-P0(:,2));
    area2 = abs((path(:,1)-P0(:,1)).*(P2(:,2)-P0(:,2)) - (path(:,2)-P0(:,2)).*(P2(:,1)-P0(:,1)));
    plan.R  = min(la.*lb.*lc./max(2*area2, 1e-9), 1e4);      % en recta, R enorme
    plan.ds = lb;

    % 1) Lo que deja cada curva
    mu = min(p.mu_d, p.mu_t);                                 % manda el eje con menos agarre
    aT = ctrl.k_agres*mu*p.g;                                 % aceleración total que da el agarre
    v  = min(sqrt(aT*plan.R), ctrl.v_cru);
    a_motor = p.Fx_drive_max/p.m;                             % lo máximo que empujan los motores

    % 2) Dos pasadas (el circuito es cerrado: lo que pasa al final afecta al principio)
    for vuelta = 1:2
        for i = N:-1:1                                        % hacia atrás: frenar a tiempo
            j  = mod(i, N) + 1;
            ax = sqrt(max(aT^2 - (v(j)^2/plan.R(i))^2, 0));
            v(i) = min(v(i), sqrt(v(j)^2 + 2*ax*plan.ds(i)));
        end
        for i = 1:N                                           % hacia delante: acelerar lo que se pueda
            j  = mod(i, N) + 1;
            ax = min(sqrt(max(aT^2 - (v(i)^2/plan.R(i))^2, 0)), a_motor);
            v(j) = min(v(j), sqrt(v(i)^2 + 2*ax*plan.ds(i)));
        end
    end
    plan.v = v;
end


% =========================================================================
% CONTROL LATERAL (misma forma que en la P4)
% =========================================================================
function [delta, mem] = controlLateral(est, path, p, mem)
% CONTROLLATERAL  Pure Pursuit (P4, Coulter 1992) que recuerda por dónde va el coche.
%   Busca el punto más cercano solo un poco por delante del anterior (mem.idx), para
%   no confundirse donde el camino se pisa a sí mismo (vueltas repetidas, cruce del 8).
%   Sirve para caminos abiertos (skidpad) y cerrados (circuito): si el último punto
%   está pegado al primero, al llegar al final sigue por el principio y cuenta la vuelta.
%     entradas: est  = estado (est.X, est.Y, est.psi, est.vx)
%               path = puntos del camino [x y] (N x 2), p = parámetros
%               mem  = memoria; mem.idx = punto por el que iba el coche (empieza en 1)
%     salidas:  delta = ángulo del volante [rad]
%               mem.idx = punto actual, mem.vueltas = vueltas completadas (circuito cerrado)

    x = est.X;  y = est.Y;  psi = est.psi;  vx = est.vx;
    L = p.ld + p.lt;  N = size(path,1);
    if ~isfield(mem, 'vueltas'), mem.vueltas = 0; end

    % 0) ¿Camino cerrado? (el último punto está tan cerca del primero como dos puntos seguidos)
    ds1     = hypot(path(2,1)-path(1,1), path(2,2)-path(1,2));
    cerrado = hypot(path(N,1)-path(1,1), path(N,2)-path(1,2)) < 2*ds1;

    % 1) ¿Dónde estoy? El punto más cercano, pero solo en la ventana de delante
    if cerrado
        ventana = mod(mem.idx - 1 + (0:p.ventana), N) + 1;   % al llegar a N, sigue por 1, 2, 3...
    else
        ventana = mem.idx : min(mem.idx + p.ventana, N);
    end
    [~, j] = min((path(ventana,1)-x).^2 + (path(ventana,2)-y).^2);
    if cerrado && ventana(j) < mem.idx - N/2
        mem.vueltas = mem.vueltas + 1;                       % ha pasado por la línea de meta
    end
    mem.idx = ventana(j);

    % 2) ¿Adónde miro? El primer punto que esté a distancia >= Ld
    Ld = p.Ld0 + p.kLd*max(vx, 0);
    k  = mem.idx;  pasos = 0;
    while pasos < N && hypot(path(k,1)-x, path(k,2)-y) < Ld
        if cerrado
            k = mod(k, N) + 1;
        elseif k < N
            k = k + 1;
        else
            break;
        end
        pasos = pasos + 1;
    end

    % 3) Pure Pursuit: ángulo hasta ese punto y volante
    alpha = atan2(path(k,2)-y, path(k,1)-x) - psi;   % ángulo entre el morro y el punto
    alpha = atan2(sin(alpha), cos(alpha));           % lo deja entre -pi y pi
    delta = atan2(2*L*sin(alpha), Ld);
    delta = max(min(delta, p.delta_max), -p.delta_max);
end


% =========================================================================
% ESTIMACIÓN DE ESTADO Y FRENADA DE EMERGENCIA (P5)
% =========================================================================
function [est, mem] = estimadorEstado(med, u, p, mem, dt)
% ESTIMADORESTADO  Filtro de Kalman extendido (EKF) que junta GPS + IMU (P5).
%   xh = [X; Y; psi; vx] estado estimado;  mem guarda xh y su covarianza P.

    % 1) Estimación anterior
    xh = mem.xh;  P = mem.P;
    X = xh(1);  Y = xh(2);  psi = xh(3);  vx = xh(4);

    % 2) Predicción con la IMU
    r_med  = med.gyro;                 % velocidad de giro medida
    ax_med = med.acc;                  % aceleración longitudinal medida
    xh_pred = [X + vx*cos(psi)*dt;
               Y + vx*sin(psi)*dt;
               psi + r_med*dt;
               vx + ax_med*dt];

    % 2.1) Jacobiano F y propagación de la covarianza
    F = [1, 0, -vx*sin(psi)*dt, cos(psi)*dt;
         0, 1,  vx*cos(psi)*dt, sin(psi)*dt;
         0, 0,  1,              0;
         0, 0,  0,              1];
    P_pred = F*P*F.' + p.Q;

    % 3) Corrección con el GPS (cuando llega)
    if med.hay_gps
        zm = [med.gps_X; med.gps_Y];                % medida de posición
        H  = [1 0 0 0; 0 1 0 0];                    % el GPS solo ve X e Y
        y  = zm - H*xh_pred;                        % innovación
        S  = H*P_pred*H.' + p.R;                    % covarianza de la innovación
        K  = P_pred*H.'/S;                          % ganancia de Kalman
        xh = xh_pred + K*y;                         % estado corregido
        P  = (eye(4) - K*H)*P_pred;                 % covarianza corregida
    else
        xh = xh_pred;  P = P_pred;                  % sin GPS: solo predicción
    end
    mem.xh = xh;  mem.P = P;

    % Formato que esperan los controladores
    est.X = xh(1);  est.Y = xh(2);  est.psi = xh(3);  est.vx = xh(4);
    est.vy = 0;                                     % no se estima
    est.r  = med.gyro;                              % el giro es el del giróscopo (con ruido)
end

function [stop, mem] = frenadoEmergencia(est, obst, p, mem)
% FRENADOEMERGENCIA  Frenada autónoma de emergencia por TTC (time to collision), P5.
    dx = obst.X - est.X;  dy = obst.Y - est.Y;
    rango = hypot(dx, dy);                                  % distancia al obstáculo
    delante = (cos(est.psi)*dx + sin(est.psi)*dy) > 0;      % ¿está en el sentido de la marcha?
    v_cierre = est.vx;
    if delante && v_cierre > 0.1
        ttc = rango/v_cierre;                               % tiempo hasta el choque [s]
    else
        ttc = inf;
    end
    disparo = delante && (ttc < p.ttc_umbral);              % ¿me lo voy a comer?
    mem.latched = mem.latched || disparo;                   % una vez activada, se queda activada
    stop = mem.latched;
end


% =========================================================================
% AUXILIAR
% =========================================================================
function est = zAest(z)
% ZAEST  Pasa el vector de estado z al formato "est" que usan los controladores (P4/P5).
    est.X = z(1);  est.Y = z(2);  est.psi = z(3);
    est.vx = z(4); est.vy = z(5); est.r = z(6);
end

function z = estAz(est)
% ESTAZ  Al revés: de "est" al vector z (para controlTV, que trabaja con z).
    z = [est.X; est.Y; est.psi; est.vx; est.vy; est.r];
end
