function [collision, normal, penetration] = rectangle_collision_SAT(verticesA, verticesB)

    collision = true;
    penetration = inf;
    normal = [0; 0];

    polygons = {verticesA, verticesB};

    for p = 1:2

        vertices = polygons{p};

        for i = 1:2

            j = mod(i,4) + 1;

            % Edge
            edge = vertices(j,:) - vertices(i,:);

            % SAT axis
            axis = [-edge(2); edge(1)];
            axis = axis / norm(axis);

            % Projection
            projA = verticesA * axis;
            projB = verticesB * axis;

            minA = min(projA);
            maxA = max(projA);
            minB = min(projB);
            maxB = max(projB);

            % No overlap -> no collision
            if maxA < minB || maxB < minA
                collision = false;
                penetration = 0;
                normal = [0; 0];
                return;
            end

            % Overlap along this axis
            overlap = min(maxA,maxB) - max(minA,minB);

            % Keep minimum penetration axis
            if overlap < penetration
                penetration = overlap;
                normal = axis;
            end
        end
    end

    % Orient normal from A -> B
    centerA = mean(verticesA,1);
    centerB = mean(verticesB,1);

    if dot(centerB-centerA,normal) < 0
        normal = -normal;
    end

end