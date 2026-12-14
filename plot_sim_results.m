function plot_sim_results(xs, x_refs, us, T, dt)

    figure;
    for i = 1:3
        plot(0:dt:T, xs(i,:)); hold on;
    end
    xlabel("Time");
    ylabel("RPY values");
    title("Roll, pitch, yaw values vs Time");
    legend("Roll (rad)", "Pitch (rad)", "Yaw (rad)");
    
    figure; hold off;
    for i = 1:3
        plot(0:dt:T, xs(i,:) - x_refs(i,:)); hold on;
    end
    xlabel("Time");
    ylabel("Errors");
    title("State error vs Time");
    legend("Roll error", "Pitch error", "Yaw error");

    figure; hold off;
    for i = 1:3
        plot(0:dt:T, us(i,:)); hold on;
    end
    xlabel("Time");
    ylabel("Torque commands");
    title("Control inputs vs Time")
    legend("Commanded roll torque", "Commanded pitch torque", "Commanded yaw torque");

end
