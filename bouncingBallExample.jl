""" Bouncing Ball Example """

include("./HybridSolver.jl")
using .HybridSolver
using LaTeXStrings
const hy = HybridSolver

################################################################################
#### BOUNCING BALL SYSTEM
################################################################################

struct BouncingBall <: HybridSystem
    g::Float64
    e::Float64
end

function hy.flow_set(sys::BouncingBall, x, t, j)
    return x[2] >= -1e-10
end

function hy.jump_set(sys::BouncingBall, x, t, j)
    return x[2] <= 1e-10 && x[4] <= 1e-10
end

function hy.flow_map!(sys::BouncingBall, dx, x, p)
    dx[1] = x[3]
    dx[2] = x[4]
    dx[3] = 0.0
    dx[4] = -sys.g
end

function hy.jump_map(sys::BouncingBall, x, p)
    x_new = copy(x)
    x_new[2] = 0.0
    x_new[4] = -sys.e * x[4]
    return x_new
end

ball = BouncingBall(9.81, 0.7)
x0 = [0.0, 3.5, 0.0, 0.0]

################################################################################
#### SIMULATION
################################################################################
solver_config = HybridSolverConfig(verbose=true, dtmax=1e-2)
solution = solve(ball, x0, 10; config=solver_config)

plt_default = plot(solution)
display(plt_default)

plt_height = plot(solution["t>= 4"], x -> x[2]^2, title="Height vs Time", ylabel="Height (m)", type=:hybrid3d)
display(plt_height)

plt_velocity = plot(solution, x -> x[4], title="Velocity vs Time", ylabel="Velocity (m/s)")
display(plt_velocity)

plt_energy = plot(solution, x -> 0.5 * (x[3]^2 + x[4]^2) + 9.81 * x[2],
    title="Total Energy", ylabel="Energy (J/kg)")
display(plt_energy)

plt_3d = plot(solution["t>=0.3"], x -> x[2], type=:hybrid3d,
              title=L"Height in Hybrid Time ($t\geq 3$)", zlabel=L"y(t,j)")
display(plt_3d)

try
    plt_vector_3d = plot(solution, x -> [x[2], x[4]], type=:hybrid3d, title="Should fail")
    println("✗ Vector function should have failed for 3D!")
catch e
    println("✓ Vector function correctly rejected for 3D: $(e.msg)")
end

println("\nTesting query interface...")

early_solution = solution["t<=2.0"]
plot_early = plot(early_solution, title=L"plot(sol[\"$t \leq 2$\"])")
display(plot_early)

few_jumps = solution["j>=1"]
plot_few = plot(few_jumps, title=L"plot(sol[\"$j \geq 1$\"])")

flow_segments = extract_flow_segments(solution)
jump_transitions = extract_jump_transitions(solution)

println("Trajectory Analysis:")
println("- Flow segments: $(length(flow_segments))")
println("- Jump transitions: $(length(jump_transitions))")

