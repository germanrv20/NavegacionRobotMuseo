function [puntosSalas, nombresSalas] = PuntosSalasMuseo()
% Secuencia cerrada por las 9 salas del museo (S1->S2->S3->S6->S9->S8->S7->S4->S5->S1).

puntosSalas = [
     1.80,  1.50;
    14.00,  4.00;
    24.00,  5.20;
    22.10, 14.00;
    21.60, 25.20;
    14.00, 23.80;
     6.40, 21.60;
     7.00, 14.00;
    14.00, 14.00;
     1.80,  1.50
];

nombresSalas = { ...
    'S1 (Inicio)', 'S2', 'S3', 'S6', 'S9', ...
    'S8', 'S7', 'S4', 'S5', 'S1 (Fin)'};

end
