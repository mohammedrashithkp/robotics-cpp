#include <iostream>
#include <cmath>
#include <utility>
#include <vector>
#include <fstream>
#include <algorithm>

struct Robot
{
	double x = 0.0;
	double y = 0.0;
	double theta = 0.0;
};

constexpr double wheel_base = 0.3; // meters
static_assert(wheel_base > 0.0, "Wheel base must be positive");

void step(Robot &r, double v_left, double v_right, double dt)
{
	double v = (v_right + v_left) / 2;
	double omega = (v_right - v_left) / wheel_base;

	r.x += v * std::cos(r.theta) * dt;
	r.y += v * std::sin(r.theta) * dt;
	r.theta += omega * dt;
};

std::pair<double, double> to_robot_frame(const Robot &r, double xw, double yw)
{
	double dx = xw - r.x;
	double dy = yw - r.y;
	double x_local = std::cos(r.theta) * dx + std::sin(r.theta) * dy;
	double y_local = -std::sin(r.theta) * dx + std::cos(r.theta) * dy;
	return {x_local, y_local};
}

int closest_path_index(const Robot &r, const std::vector<std::pair<double, double>> &path)
{
	int best = 0;
	double best_d2 = 1e18;
	for (int i = 0; i < (int)path.size(); ++i)
	{
		double dx = path[i].first - r.x;
		double dy = path[i].second - r.y;
		double d2 = dx * dx + dy * dy;

		if (d2 < best_d2)
		{
			best_d2 = d2;
			best = i;
		}
	}
	return best;
}

std::pair<double, double> lookahead_point(
	const Robot &r,
	const std::vector<std::pair<double, double>> &path,
	double L)
{
	int start = closest_path_index(r, path);
	for (int i = start; i < (int)path.size(); ++i)
	{ // traverse through the path for next index
		double dx = path[i].first - r.x;
		double dy = path[i].second - r.y;
		if (dx * dx + dy * dy >= L * L)
			return path[i]; // when it finds a waypoint with euclidian distance  at least L distant away it returns that as next point to move
	}
	return path.back(); // if robot is near end of route and no remaining points in path are L away , it returns the final destination co-ordinate
}

struct WheelCommands
{
	double v_left;
	double v_right;
};

WheelCommands pure_pursuit_step(
	const Robot &r,
	const std::vector<std::pair<double, double>> &path,
	double v_desired,
	double L)
{
	auto lp = lookahead_point(r, path, L);
	auto [lx, ly] = to_robot_frame(r, lp.first, lp.second);

	double L2 = lx * lx + ly * ly;
	double kappa = (L2 > 1e-9) ? (2.0 * ly / L2) : 0.0;

	double omega = v_desired * kappa;
	double v_left = v_desired - omega * wheel_base / 2.0;
	double v_right = v_desired + omega * wheel_base / 2.0;

	v_left = std::clamp(v_left, -1.0, 1.0);
	v_right = std::clamp(v_right, -1.0, 1.0);

	return {v_left, v_right};
}

int main()
{

	Robot t{0, 0, 0};
	auto [a, b] = to_robot_frame(t, 3, 1);
	std::cout << "theta=0: " << a << "," << b << "\n"; // 3,1

	t.theta = M_PI / 2;
	auto [c, d] = to_robot_frame(t, 3, 1);
	std::cout << "theta=90: " << c << "," << d << "\n"; // 1,-3

	auto [e, f] = to_robot_frame(t, 2, 2);
	std::cout << "theta=90 P22: " << e << "," << f << "\n"; // 2,-2

	t.theta = M_PI;
	auto [g, h] = to_robot_frame(t, 2, 2);
	std::cout << "theta=180:  " << g << ", " << h << "\n"; // -2, -2

	t.theta = -M_PI / 2;
	auto [i, j] = to_robot_frame(t, 2, 2);
	std::cout << "theta=-90:  " << i << ", " << j << "\n"; // -2, 2

	Robot r1;
	// drive straight at 1 m/s for 2seconds
	for (int i = 0; i < 200; i++)
	{
		step(r1, 1.0, 1.0, 0.01);
	}

	std::cout << "After straight motion for 2 seconds"
			  << " x := " << r1.x << ","
			  << " y:= " << r1.y << ","
			  << " theta:= " << r1.theta << "\n";

	Robot r2;
	// Rotate in place. We want theta to reach pi/2.
	// omega = (v_right - v_left) / wheel_base = 2 / 0.3 = 6.667 rad/s
	// Time needed = (pi/2) / 6.667 ≈ 0.2356 s → 24 steps at dt=0.01

	for (int i = 0; i < 24; i++)
	{
		step(r2, -1.0, 1.0, 0.01);
	}

	std::cout << "After rotation "
			  << "x:= " << r2.x << ","
			  << "y:= " << r2.y << ","
			  << "theta:= " << r2.theta << "\n";

	std::vector<std::pair<double, double>> sq = {{0, 0}, {5, 0}, {5, 5}, {0, 5}, {0, 0}};
	Robot r3{0.1, 0.1, 0};
	std::cout << "near (0,0): idx=" << closest_path_index(r3, sq) << "\n"; // 0
	Robot r4{4.9, 0.1, 0};
	std::cout << "near (5,0): idx=" << closest_path_index(r4, sq) << "\n"; // 1
	Robot r5{4.9, 4.9, 0};
	std::cout << "near (5,5): idx=" << closest_path_index(r5, sq) << "\n"; // 2

	Robot r6{0, 0, 0};
	auto lp = lookahead_point(r6, sq, 1.0);
	std::cout << "lookahead: (" << lp.first << ", " << lp.second << ")\n"; // (5, 0)

	std::vector<std::pair<double, double>> line = {{0, 0}, {5, 0}};
	WheelCommands cmd_r6 = pure_pursuit_step(r6, line, 0.5, 1.0);					   // desired velocity is 0.5 m/s ,1m is lookahead distance
	std::cout << "straight: vl=" << cmd_r6.v_left << " vr=" << cmd_r6.v_right << "\n"; // |cmd.v_left - 0.5| < 1e-6  and  |cmd.v_right - 0.5| < 1e-6

	Robot r7{0, 0, -0.3};
	WheelCommands cmd_r7 = pure_pursuit_step(r7, line, 0.5, 1.0);
	std::cout << "turn: vl=" << cmd_r7.v_left << " vr=" << cmd_r7.v_right << "\n"; // assert: cmd.v_right > cmd.v_left

	Robot r8{0, 0, 0};
	const double v = 0.5;
	const double L = 1.0;
	const double dt = 0.01;

	std::ofstream csv("trajectory.csv");
	csv << "t,x,y,theta,v_left,v_right\n";

	double time = 0.0;
	int steps = 0;
	const int max_steps = 5000; // 50s is set to max for safety
	int last_idx = 0;
	int laps_done = 0;

	while (steps < max_steps)
	{
		int idx = closest_path_index(r8, sq);
		if (idx < last_idx - 1)
			laps_done++;
		last_idx = idx;
		
		// due to weakness of closest waypoint index for closed paths , indexing wont help us reach the destination 
		// if (laps_done >= 1 && idx == 0)
		// 	break;



		// works for open path , but not for closed as start = end
		// double dx = r8.x - sq.back().first;
		// double dy = r8.y - sq.back().second;
		// if (dx * dx + dy * dy < 0.1 * 0.1)
		// 	break; // stop when within 0.1m of final waypoint

if (laps_done>=1 && idx==0){
	double dx = r8.x - sq.back().first;
	double dy = r8.y - sq.back().second;
	if (dx*dx + dy*dy < 0.1*0.1) break;
}

		WheelCommands cmd_r8 = pure_pursuit_step(r8, sq, v, L);
		step(r8, cmd_r8.v_left, cmd_r8.v_right, dt);

		time += dt;
		steps++;
		csv << time << "," << r8.x << "," << r8.y << "," << r8.theta << "," << cmd_r8.v_left << "," << cmd_r8.v_right << "\n";
	}
	std::cout << "Square done in " << time << " s, "
			  << steps << " steps\n";
	std::cout << "Final pose: x=" << r8.x << " y=" << r8.y
			  << " th=" << r8.theta << "\n";

	return 0;
}

// ============================================================
// Derivation notes (write in your own words):
//
// 0. Why omega = (v_right - v_left) / wheel_base ?
// Consider the robot turning about an instantaneous center of rotation (ICR).
// The left wheel and right wheel trace concentric circles.
// The relative velocity of the right wheel with respect to the left is v_right - v_left.
// This relative velocity is entirely due to rotation about the left wheel as the pivot, so v_right - v_left = omega × wheel_base.
// Rearranging gives omega = (v_right - v_left) / wheel_base.

// 1. What happens physically if wheel_base = 0?
// Both wheels attached on the same point without any gap.
// If wheel_base = -1, this is a division by zero. In C++ floating-point, that does not crash—it produces inf (infinity) or nan (not-a-number). Then theta += omega * dt becomes inf or nan, and then cos(theta) and sin(theta) become nan, and the robot pose becomes garbage. Your simulation silently produces nonsense instead of erroring.
// 2. Why do we update x, y before theta in step()?
//    Does updating theta first change the straight-line test?
//    For Euler integration of the unicycle model, position is updated with the current heading, then heading is updated. For straight-line motion the order is irrelevant since omega = -1, but for curved motion the order affects the integration error, and the standard convention is position-first
// ============================================================
