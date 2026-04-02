function [d,F] = divide_in_cycle(displ, force, max_cycle)
    n_element = length(displ);
    elementPerCycle = n_element / max_cycle;
    for i = 1 : max_cycle
        d(i,:) = displ((i-1)*elementPerCycle + 1 : i*elementPerCycle);
        F(i,:) = force((i-1)*elementPerCycle + 1 : i*elementPerCycle);
    end
end