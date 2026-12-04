i=i;

% COMPUTE COLLISION
vertices1 = vehicle_rectangle(x0_car1, car);
vertices2 = vehicle_rectangle(x0_car2, car);

[collision(i), normal(i,:), penetration(i)] = ...
    rectangle_collision_SAT(vertices1, vertices2);

% Initialize collision loads
Fx_c1 = 0;
Fy_c1 = 0;
Mz_c1 = 0;

Fx_c2 = 0;
Fy_c2 = 0;
Mz_c2 = 0;

if collision(i)

    % CONTACT POINT
    polyA = polyshape(vertices1(:,1), vertices1(:,2));
    polyB = polyshape(vertices2(:,1), vertices2(:,2));

    overlap_region = intersect(polyA,polyB);

    [Px,Py] = centroid(overlap_region);
    P_contact(i,:) = [Px,Py];

    % LEVER ARMS
    CG1 = x0_car1(1:2)';
    CG2 = x0_car2(1:2)';

    r1 = P_contact(i,:) - CG1;
    r2 = P_contact(i,:) - CG2;

    % VELOCITY AT CONTACT POINT
    yaw1 = x0_car1(3);
    yaw2 = x0_car2(3);

    R1 = [cos(yaw1), -sin(yaw1);
          sin(yaw1),  cos(yaw1)];
    R2 = [cos(yaw2), -sin(yaw2);
          sin(yaw2),  cos(yaw2)];

    vCG1 = R1 * x0_car1(4:5);
    vCG2 = R2 * x0_car2(4:5);

    yaw_rate1 = x0_car1(6);
    yaw_rate2 = x0_car2(6);

    r1_col = r1';
    r2_col = r2';

    vP1 = vCG1 + [-yaw_rate1*r1_col(2);
                   yaw_rate1*r1_col(1)];
    vP2 = vCG2 + [-yaw_rate2*r2_col(2);
                   yaw_rate2*r2_col(1)];

    n = normal(i,:)';

    v_rel = vP2 - vP1;
    v_n(i) = dot(v_rel,n);

    % NORMAL CONTACT FORCE
    Fn = K_COLLISION * penetration(i) - C_COLLISION * v_n(i);
    Fn = max(Fn,0);

    F_contact = Fn * normal(i,:);

    % ACTION-REACTION
    Fx_c1 = -F_contact(1);
    Fy_c1 = -F_contact(2);
    Fx_c2 =  F_contact(1);
    Fy_c2 =  F_contact(2);


    % COLLISION MOMENTS
    Mz_c1 = r1(1)*Fy_c1 - r1(2)*Fx_c1;
    Mz_c2 = r2(1)*Fy_c2 - r2(2)*Fx_c2;

end