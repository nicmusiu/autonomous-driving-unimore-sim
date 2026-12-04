function vertices = vehicle_rectangle(x, car)

    X   = x(1);
    Y   = x(2);
    yaw = x(3);

    L = car.length;
    W = car.width;

    % Vehicle rectangle in body frame
    corners_body = [ L/2,  W/2;
                     L/2, -W/2;
                    -L/2, -W/2;
                    -L/2,  W/2]';

    % Body -> world rotation
    R = [cos(yaw), -sin(yaw);
         sin(yaw),  cos(yaw)];

    corners_world = R * corners_body;

    corners_world(1,:) = corners_world(1,:) + X;
    corners_world(2,:) = corners_world(2,:) + Y;

    vertices = corners_world';

end