function dMin = distanciaPuntoRuta(punto, ruta)

if size(ruta,1) == 1
    dMin = hypot(punto(1)-ruta(1,1), ...
        punto(2)-ruta(1,2));
    return;
end

dMin = inf;

for k = 1:size(ruta,1)-1

    A = ruta(k,:);
    B = ruta(k+1,:);

    AB = B-A;
    AP = punto-A;

    longitud2 = dot(AB,AB);

    if longitud2 < 1e-12
        proyeccion = A;
    else
        t = dot(AP,AB)/longitud2;
        t = max(0,min(1,t));

        proyeccion = A+t*AB;
    end

    d = hypot(punto(1)-proyeccion(1), ...
        punto(2)-proyeccion(2));

    dMin = min(dMin,d);

end

end
