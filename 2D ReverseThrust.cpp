#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
using namespace std;

class ThrustEngine {
protected:
	double FuelConsumptionRate; // Propellant consumption rate (kg/s)
	double ExhaustVelocity;     // Exhaust velocity (m/s)
	double exitPressure;        // Nozzle exit pressure (Pa)
	double exitArea;            // Nozzle exit area (m^2)
	double minimumThrottle;     // Minimum stable throttle fraction
	double ignitionDelay;       // Delay before ignition after a start command (s)
	double throttleRampTime;    // Time to ramp from minimum to maximum throttle (s)
	double actualThrottle = 0.0;
	double ignitionElapsed = 0.0;
	bool ignitionStarted = false;
	bool ignited = false;
public:
	ThrustEngine(double FuelConsumptionRate, double ExhaustVelocity, double exitPressure, double exitArea, double minimumThrottle, double ignitionDelay, double throttleRampTime) {
		this->FuelConsumptionRate = FuelConsumptionRate;
		this->ExhaustVelocity = ExhaustVelocity;
		this->exitPressure = exitPressure;
		this->exitArea = exitArea;
		this->minimumThrottle = minimumThrottle;
		this->ignitionDelay = ignitionDelay;
		this->throttleRampTime = throttleRampTime;
	}
	double getMinimumThrottle() const { return minimumThrottle; }
	double getIgnitionDelay() const { return ignitionDelay; }
	double getThrottleRampTime() const { return throttleRampTime; }
	bool isIgnited() const { return ignited; }
	double getFuelConsumptionRate(double throttle) const { return FuelConsumptionRate * throttle; }
	double getMaxThrust(double ambientPressure) const {
		return FuelConsumptionRate * ExhaustVelocity + (exitPressure - ambientPressure) * exitArea;
	}
	double getThrust(double throttle, double ambientPressure) const { return getMaxThrust(ambientPressure) * throttle; }

	double advanceThrottle(double requestedThrottle, double dt) {
		double fullDuration = dt;
		requestedThrottle = std::max(0.0, std::min(1.0, requestedThrottle));
		if (requestedThrottle > 0.0 && !ignitionStarted && !ignited) {
			ignitionStarted = true;
			ignitionElapsed = 0.0;
		}
		if (!ignited) {
			if (requestedThrottle <= 0.0) {
				ignitionStarted = false;
				ignitionElapsed = 0.0;
				return 0.0;
			}
			double ignitionWait = std::min(dt, std::max(0.0, ignitionDelay - ignitionElapsed));
			ignitionElapsed += ignitionWait;
			if (ignitionElapsed < ignitionDelay) {
				return 0.0;
			}
			ignited = true;
			actualThrottle = minimumThrottle;
			dt -= ignitionWait;
		}

		if (dt <= 0.0) {
			return 0.0;
		}
		double throttleRate = std::max(1e-9, (1.0 - minimumThrottle) / throttleRampTime);
		double throttleIntegral = 0.0;
		if (requestedThrottle <= 0.0) {
			if (actualThrottle > minimumThrottle) {
				double rampDuration = std::min(dt, (actualThrottle - minimumThrottle) / throttleRate);
				double rampEnd = actualThrottle - throttleRate * rampDuration;
				throttleIntegral = (actualThrottle + rampEnd) * 0.5 * rampDuration;
				actualThrottle = rampEnd;
			}
			if (actualThrottle <= minimumThrottle) {
				actualThrottle = 0.0;
				ignited = false;
				ignitionStarted = false;
				ignitionElapsed = 0.0;
			}
		}
		else {
			double targetThrottle = std::max(minimumThrottle, requestedThrottle);
			double change = targetThrottle - actualThrottle;
			double rampDuration = std::min(dt, std::abs(change) / throttleRate);
			double rampEnd = actualThrottle + std::copysign(throttleRate * rampDuration, change);
			throttleIntegral = (actualThrottle + rampEnd) * 0.5 * rampDuration + targetThrottle * (dt - rampDuration);
			actualThrottle = rampEnd;
		}
		return throttleIntegral / fullDuration;
	}

	void shutdown() {
		actualThrottle = 0.0;
		ignitionStarted = false;
		ignited = false;
		ignitionElapsed = 0.0;
	}
};

struct Vec2 {
	double x = 0.0;
	double y = 0.0;
};

struct State {
	Vec2 position;
	Vec2 velocity;
	double pitch = 0.0;
	double angularVelocity = 0.0;
	double gimbalAngle = 0.0;
	double propellantMass = 0.0;
};

struct Vehicle {
	double dryMass = 0.0;
	double length = 0.0;
	double radius = 0.0;
	double engineArm = 0.0;
	double centerOfPressureOffset = 0.0;
	double normalForceSlope = 0.0;
	double dragCoefficient = 0.0;
	double referenceArea = 0.0;
	double seaLevelAirDensity = 0.0;
	double seaLevelPressure = 0.0;
	double seaLevelGravity = 0.0;
	double groundWind = 0.0;
	double windShear = 0.0;
	double windScaleHeight = 1.0;
	const double atmosphereScaleHeight = 8500.0;

	double mass(const State& state) const { return dryMass + state.propellantMass; }
	double inertia(const State& state) const { return mass(state) * (length * length + 3.0 * radius * radius) / 12.0; }
	double density(double altitude) const { return seaLevelAirDensity * std::exp(-std::max(0.0, altitude) / atmosphereScaleHeight); }
	double pressure(double altitude) const { return seaLevelPressure * std::exp(-std::max(0.0, altitude) / atmosphereScaleHeight); }
	double gravity(double altitude) const {
		const double earthRadius = 6371000.0;
		double ratio = earthRadius / (earthRadius + std::max(0.0, altitude));
		return seaLevelGravity * ratio * ratio;
	}
	double wind(double altitude) const { return groundWind + windShear * (1.0 - std::exp(-std::max(0.0, altitude) / windScaleHeight)); }
};

struct StateDerivative {
	Vec2 position;
	Vec2 velocity;
	double pitch;
	double angularVelocity;
	double propellantMass;
};

struct GNCCommand {
	double targetPitch = 0.0;
	double targetGimbal = 0.0;
	double requestedThrottle = 0.0;
	double stoppingDistance = 0.0;
};

static double wrapAngle(double angle) {
	const double pi = std::acos(-1.0);
	while (angle > pi) angle -= 2.0 * pi;
	while (angle < -pi) angle += 2.0 * pi;
	return angle;
}

static double aerodynamicMoment(const State& state, const Vehicle& vehicle) {
	Vec2 relativeAirVelocity{ state.velocity.x - vehicle.wind(state.position.y), state.velocity.y };
	double airspeed = std::sqrt(relativeAirVelocity.x * relativeAirVelocity.x + relativeAirVelocity.y * relativeAirVelocity.y);
	if (airspeed < 1e-6 || vehicle.centerOfPressureOffset == 0.0 || vehicle.normalForceSlope == 0.0) return 0.0;
	double angleOfAttack = wrapAngle(state.pitch - std::atan2(-relativeAirVelocity.x, -relativeAirVelocity.y));
	double q = 0.5 * vehicle.density(state.position.y) * airspeed * airspeed;
	return -q * vehicle.referenceArea * vehicle.normalForceSlope * angleOfAttack * vehicle.centerOfPressureOffset;
}

static StateDerivative derivative(const State& state, const Vehicle& vehicle, const ThrustEngine& engine, double throttle, double gimbalAngle) {
	double mass = vehicle.mass(state);
	double thrust = engine.getThrust(throttle, vehicle.pressure(state.position.y));
	double airVx = state.velocity.x - vehicle.wind(state.position.y);
	double airVy = state.velocity.y;
	double airspeed = std::sqrt(airVx * airVx + airVy * airVy);
	double dragFactor = -0.5 * vehicle.dragCoefficient * vehicle.density(state.position.y) * vehicle.referenceArea * airspeed / mass;
	double totalThrustAngle = state.pitch + gimbalAngle;
	double torque = -thrust * std::sin(gimbalAngle) * vehicle.engineArm + aerodynamicMoment(state, vehicle);
	return {
		state.velocity,
		{ dragFactor * airVx + thrust / mass * std::sin(totalThrustAngle),
			-vehicle.gravity(state.position.y) + dragFactor * airVy + thrust / mass * std::cos(totalThrustAngle) },
		state.angularVelocity,
		torque / vehicle.inertia(state),
		-engine.getFuelConsumptionRate(throttle)
	};
}

static State shifted(const State& state, const StateDerivative& derivativeValue, double dt) {
	State result = state;
	result.position.x += derivativeValue.position.x * dt;
	result.position.y += derivativeValue.position.y * dt;
	result.velocity.x += derivativeValue.velocity.x * dt;
	result.velocity.y += derivativeValue.velocity.y * dt;
	result.pitch += derivativeValue.pitch * dt;
	result.angularVelocity += derivativeValue.angularVelocity * dt;
	result.propellantMass += derivativeValue.propellantMass * dt;
	return result;
}

static State integrateRK4(const State& state, double dt, const Vehicle& vehicle, const ThrustEngine& engine, double throttle, double gimbalAngle) {
	StateDerivative k1 = derivative(state, vehicle, engine, throttle, gimbalAngle);
	StateDerivative k2 = derivative(shifted(state, k1, dt * 0.5), vehicle, engine, throttle, gimbalAngle);
	StateDerivative k3 = derivative(shifted(state, k2, dt * 0.5), vehicle, engine, throttle, gimbalAngle);
	StateDerivative k4 = derivative(shifted(state, k3, dt), vehicle, engine, throttle, gimbalAngle);
	State result = state;
	result.position.x += dt * (k1.position.x + 2.0 * k2.position.x + 2.0 * k3.position.x + k4.position.x) / 6.0;
	result.position.y += dt * (k1.position.y + 2.0 * k2.position.y + 2.0 * k3.position.y + k4.position.y) / 6.0;
	result.velocity.x += dt * (k1.velocity.x + 2.0 * k2.velocity.x + 2.0 * k3.velocity.x + k4.velocity.x) / 6.0;
	result.velocity.y += dt * (k1.velocity.y + 2.0 * k2.velocity.y + 2.0 * k3.velocity.y + k4.velocity.y) / 6.0;
	result.pitch += dt * (k1.pitch + 2.0 * k2.pitch + 2.0 * k3.pitch + k4.pitch) / 6.0;
	result.angularVelocity += dt * (k1.angularVelocity + 2.0 * k2.angularVelocity + 2.0 * k3.angularVelocity + k4.angularVelocity) / 6.0;
	result.propellantMass += dt * (k1.propellantMass + 2.0 * k2.propellantMass + 2.0 * k3.propellantMass + k4.propellantMass) / 6.0;
	return result;
}

class GNCController {
	bool burnStarted = false;
	const double safetyMargin = 1.05;
	const double maximumPitch = 25.0 * std::acos(-1.0) / 180.0;
	const double maximumGimbal = 10.0 * std::acos(-1.0) / 180.0;
	const double maximumGimbalRate = 20.0 * std::acos(-1.0) / 180.0;
public:
	GNCCommand command(const State& state, const Vehicle& vehicle, const ThrustEngine& engine, double dt, double targetX) {
		GNCCommand result;
		double maxThrust = engine.getMaxThrust(vehicle.pressure(state.position.y));
		result.stoppingDistance = stoppingDistance(state, vehicle, engine);
		double downSpeed = std::max(0.0, -state.velocity.y);
		double responseTime = engine.getIgnitionDelay() + engine.getThrottleRampTime();
		double responseDistance = downSpeed * responseTime + 0.5 * vehicle.gravity(state.position.y) * responseTime * responseTime;
		if (!burnStarted && state.velocity.y < 0.0 &&
			(!std::isfinite(result.stoppingDistance) || state.position.y <= safetyMargin * result.stoppingDistance + responseDistance)) {
			burnStarted = true;
		}

		double desiredXAcceleration = 0.0;
		double desiredYAcceleration = 0.0;
		if (burnStarted) {
			double availableBrakingAcceleration = maxThrust / vehicle.mass(state) - vehicle.gravity(state.position.y);
			double brakingAcceleration = std::max(0.5, std::min(8.0, availableBrakingAcceleration * 0.10));
			double targetVy = -std::min(10.0, std::sqrt(0.25 + 2.0 * brakingAcceleration * std::max(0.0, state.position.y)));
			desiredXAcceleration = std::max(-6.0, std::min(6.0, 0.04 * (targetX - state.position.x) - 0.40 * state.velocity.x));
			desiredYAcceleration = 3.0 * (targetVy - state.velocity.y);
		}

		double airVx = state.velocity.x - vehicle.wind(state.position.y);
		double airVy = state.velocity.y;
		double airspeed = std::sqrt(airVx * airVx + airVy * airVy);
		double dragFactor = -0.5 * vehicle.dragCoefficient * vehicle.density(state.position.y) * vehicle.referenceArea * airspeed / vehicle.mass(state);
		double requestedFx = vehicle.mass(state) * (desiredXAcceleration - dragFactor * airVx);
		double requestedFy = vehicle.mass(state) * (desiredYAcceleration + vehicle.gravity(state.position.y) - dragFactor * airVy);
		if (!burnStarted || requestedFy < 0.0) {
			requestedFx = 0.0;
			requestedFy = 0.0;
		}

		result.targetPitch = std::atan2(requestedFx, std::max(0.0, requestedFy));
		result.targetPitch = std::max(-maximumPitch, std::min(maximumPitch, result.targetPitch));
		double inertia = vehicle.inertia(state);
		const double naturalFrequency = 1.5;
		const double dampingRatio = 0.9;
		double desiredTorque = inertia * naturalFrequency * naturalFrequency * wrapAngle(result.targetPitch - state.pitch)
			- 2.0 * dampingRatio * inertia * naturalFrequency * state.angularVelocity;
		double requiredTvcTorque = desiredTorque - aerodynamicMoment(state, vehicle);
		double estimatedThrust = std::max(maxThrust * engine.getMinimumThrottle(), maxThrust * 0.5);
		double requiredSin = vehicle.engineArm > 0.0 && estimatedThrust > 0.0
			? std::max(-std::sin(maximumGimbal), std::min(std::sin(maximumGimbal), -requiredTvcTorque / (estimatedThrust * vehicle.engineArm)))
			: 0.0;
		double desiredGimbal = std::asin(requiredSin);
		result.targetGimbal = std::max(state.gimbalAngle - maximumGimbalRate * dt,
			std::min(state.gimbalAngle + maximumGimbalRate * dt, desiredGimbal));

		double actualThrustAngle = state.pitch + result.targetGimbal;
		double thrustRequired = requestedFy > 0.0 ? requestedFy / std::max(0.1, std::cos(actualThrustAngle)) : 0.0;
		result.requestedThrottle = std::max(0.0, std::min(1.0, thrustRequired / maxThrust));
		if (result.requestedThrottle > 0.0 && result.requestedThrottle < engine.getMinimumThrottle()) {
			result.requestedThrottle = engine.isIgnited() && result.requestedThrottle >= 0.8 * engine.getMinimumThrottle()
				? engine.getMinimumThrottle() : 0.0;
		}
		if (!burnStarted || state.propellantMass <= 0.0) result.requestedThrottle = 0.0;
		return result;
	}

private:
	double stoppingDistance(const State& initial, const Vehicle& vehicle, const ThrustEngine& engine) const {
		if (initial.velocity.y >= 0.0) return 0.0;
		State estimate = initial;
		const double step = 0.05;
		double traveled = 0.0;
		for (int i = 0; i < 20000; ++i) {
			double mass = vehicle.mass(estimate);
			if (estimate.propellantMass <= 0.0) return std::numeric_limits<double>::infinity();
			double thrust = engine.getMaxThrust(vehicle.pressure(estimate.position.y));
			if (thrust / mass <= vehicle.gravity(estimate.position.y)) return std::numeric_limits<double>::infinity();
			double airVx = estimate.velocity.x - vehicle.wind(estimate.position.y);
			double airspeed = std::sqrt(airVx * airVx + estimate.velocity.y * estimate.velocity.y);
			double dragY = -0.5 * vehicle.dragCoefficient * vehicle.density(estimate.position.y) * vehicle.referenceArea * airspeed * estimate.velocity.y / mass;
			double acceleration = thrust / mass - vehicle.gravity(estimate.position.y) + dragY;
			double nextVy = estimate.velocity.y + acceleration * step;
			if (nextVy >= 0.0) {
				double fraction = -estimate.velocity.y / (nextVy - estimate.velocity.y);
				traveled += -0.5 * estimate.velocity.y * step * fraction;
				return traveled;
			}
			traveled += -0.5 * (estimate.velocity.y + nextVy) * step;
			estimate.position.y -= 0.5 * (estimate.velocity.y + nextVy) * step;
			estimate.velocity.y = nextVy;
			estimate.propellantMass -= engine.getFuelConsumptionRate(1.0) * step;
			if (estimate.position.y <= 0.0) return std::numeric_limits<double>::infinity();
		}
		return std::numeric_limits<double>::infinity();
	}
};

class Simulator {
public:
	static int run(const Vehicle& vehicle, ThrustEngine& engine, State state, double targetX) {
		const double dt = 0.01;
		const double maxSimulationTime = 3600.0;
		const double radiansPerDegree = std::acos(-1.0) / 180.0;
		GNCController controller;
		double currentTime = 0.0;
		double pathDistance = 0.0;
		double fuelConsumed = 0.0;
		double nextConsoleTime = 0.0;
		bool landed = false;

		ofstream csv("trajectory.csv");
		if (!csv) { cerr << "Cannot open trajectory.csv.\n"; return 1; }
		csv << "time_s,x_m,y_m,vx_mps,vy_mps,pitch_deg,omega_deg_s,gimbal_deg,target_pitch_deg,wind_vx_mps,speed_mps,throttle_average,mass_kg,propellant_kg,ax_mps2,ay_mps2,gravity_mps2,engine_ignited,stopping_distance_m\n";
		csv << std::setprecision(10);

		while (state.position.y > 0.0 && currentTime < maxSimulationTime) {
			State initial = state;
			GNCCommand command = controller.command(initial, vehicle, engine, dt, targetX);
			double throttle = engine.advanceThrottle(command.requestedThrottle, dt);
			double maximumAverageThrottle = initial.propellantMass / (engine.getFuelConsumptionRate(1.0) * dt);
			if (throttle > maximumAverageThrottle) { throttle = maximumAverageThrottle; engine.shutdown(); }
			state.gimbalAngle = command.targetGimbal;
			StateDerivative initialDerivative = derivative(state, vehicle, engine, throttle, state.gimbalAngle);
			State next = integrateRK4(state, dt, vehicle, engine, throttle, state.gimbalAngle);

			double stepFraction = 1.0;
			if (next.position.y <= 0.0) {
				stepFraction = state.position.y / (state.position.y - next.position.y);
				next = integrateRK4(state, dt * stepFraction, vehicle, engine, throttle, state.gimbalAngle);
				next.position.y = 0.0;
				landed = true;
			}
			next.propellantMass = std::max(0.0, std::min(initial.propellantMass, next.propellantMass));
			fuelConsumed += initial.propellantMass - next.propellantMass;
			pathDistance += std::hypot(next.position.x - initial.position.x, next.position.y - initial.position.y);
			currentTime += dt * stepFraction;
			state = next;
			double speed = std::hypot(state.velocity.x, state.velocity.y);
			csv << currentTime << ',' << state.position.x << ',' << state.position.y << ',' << state.velocity.x << ',' << state.velocity.y << ','
				<< state.pitch / radiansPerDegree << ',' << state.angularVelocity / radiansPerDegree << ',' << state.gimbalAngle / radiansPerDegree << ','
				<< command.targetPitch / radiansPerDegree << ',' << vehicle.wind(state.position.y) << ',' << speed << ',' << throttle << ','
				<< vehicle.mass(state) << ',' << state.propellantMass << ',' << initialDerivative.velocity.x << ',' << initialDerivative.velocity.y << ','
				<< vehicle.gravity(state.position.y) << ',' << (throttle > 0.0 ? 1 : 0) << ',' << command.stoppingDistance << '\n';
			if (!csv) { cerr << "Failed writing trajectory.csv.\n"; return 1; }

			if (landed || currentTime >= nextConsoleTime) {
				cout << "Time: " << currentTime << " s | Position: (" << state.position.x << ", " << state.position.y
					<< ") m | Velocity: (" << state.velocity.x << ", " << state.velocity.y << ") m/s | Pitch: " << state.pitch / radiansPerDegree
					<< " deg | Omega: " << state.angularVelocity / radiansPerDegree << " deg/s | Gimbal: " << state.gimbalAngle / radiansPerDegree
					<< " deg | Throttle: " << throttle * 100.0 << "% | Stop distance: " << command.stoppingDistance << " m\n";
				nextConsoleTime = std::floor(currentTime) + 1.0;
			}
			if (landed) break;
		}

		double verticalSpeed = std::abs(state.velocity.y);
		double horizontalSpeed = std::abs(state.velocity.x);
		double pitchDegrees = std::abs(state.pitch / radiansPerDegree);
		double angularRateDegrees = std::abs(state.angularVelocity / radiansPerDegree);
		bool verticalOk = landed && verticalSpeed <= 2.5;
		bool horizontalOk = landed && horizontalSpeed <= 1.0;
		bool pitchOk = landed && pitchDegrees <= 5.0;
		bool angularRateOk = landed && angularRateDegrees <= 3.0;
		std::cout << (landed ? "Ground contact reached.\n" : "Simulation ended before ground contact.\n");
		std::cout << "Vertical speed <= 2.5 m/s: " << (verticalOk ? "PASS" : "FAIL") << " (" << verticalSpeed << ")\n";
		std::cout << "Horizontal speed <= 1.0 m/s: " << (horizontalOk ? "PASS" : "FAIL") << " (" << horizontalSpeed << ")\n";
		std::cout << "Pitch <= 5 deg: " << (pitchOk ? "PASS" : "FAIL") << " (" << pitchDegrees << ")\n";
		std::cout << "Angular rate <= 3 deg/s: " << (angularRateOk ? "PASS" : "FAIL") << " (" << angularRateDegrees << ")\n";
		std::cout << "Landing assessment: " << (verticalOk && horizontalOk && pitchOk && angularRateOk ? "SUCCESS" : "FAILURE") << std::endl;
		std::cout << "Elapsed: " << currentTime << " s | Position: (" << state.position.x << ", " << state.position.y << ") m" << std::endl;
		std::cout << "Final velocity: (" << state.velocity.x << ", " << state.velocity.y << ") m/s" << std::endl;
		std::cout << "Pitch: " << state.pitch / radiansPerDegree << " deg | Angular rate: " << state.angularVelocity / radiansPerDegree << " deg/s" << std::endl;
		std::cout << "Path: " << pathDistance << " m | Fuel used: " << fuelConsumed << " kg | Fuel remaining: " << state.propellantMass << " kg" << std::endl;
		csv.close();
		if (!csv) { cerr << "Failed finalizing trajectory.csv.\n"; return 1; }
		std::cout << "Wrote trajectory.csv.\n";
		return 0;
	}
};

int main() {
	double fuelFlow = 0.0, exhaustVelocity = 0.0, exitPressure = 0.0, seaLevelPressure = 0.0, exitArea = 0.0;
	double minThrottle = 0.0, ignitionDelay = 0.0, rampTime = 0.0;
	cout << "Engine: max fuel flow, exhaust velocity, exit pressure, sea-level pressure, exit area, min throttle, ignition delay, throttle ramp time: ";
	if (!(cin >> fuelFlow >> exhaustVelocity >> exitPressure >> seaLevelPressure >> exitArea >> minThrottle >> ignitionDelay >> rampTime)) { cerr << "Invalid engine input.\n"; return 1; }
	ThrustEngine engine(fuelFlow, exhaustVelocity, exitPressure, exitArea, minThrottle, ignitionDelay, rampTime);

	Vehicle vehicle;
	State initial;
	double pitchDegrees = 0.0, omegaDegrees = 0.0, targetX = 0.0;
	cout << "Vehicle: x, altitude, vx, vy, pitch_deg, omega_deg_s, dry_mass, propellant, gravity, Cd, sea_level_density, area, target_x, length, radius, engine_arm, CoP_offset, normal_force_slope, ground_wind, wind_shear, wind_scale_height: ";
	if (!(cin >> initial.position.x >> initial.position.y >> initial.velocity.x >> initial.velocity.y >> pitchDegrees >> omegaDegrees
		>> vehicle.dryMass >> initial.propellantMass >> vehicle.seaLevelGravity >> vehicle.dragCoefficient >> vehicle.seaLevelAirDensity
		>> vehicle.referenceArea >> targetX >> vehicle.length >> vehicle.radius >> vehicle.engineArm >> vehicle.centerOfPressureOffset
		>> vehicle.normalForceSlope >> vehicle.groundWind >> vehicle.windShear >> vehicle.windScaleHeight)) { cerr << "Invalid vehicle input.\n"; return 1; }
	const double toRadians = std::acos(-1.0) / 180.0;
	initial.pitch = pitchDegrees * toRadians;
	initial.angularVelocity = omegaDegrees * toRadians;
	vehicle.seaLevelPressure = seaLevelPressure;
	if (fuelFlow <= 0.0 || exhaustVelocity <= 0.0 || seaLevelPressure <= 0.0 || exitArea < 0.0 || minThrottle <= 0.0 || minThrottle > 1.0 || ignitionDelay < 0.0 || rampTime <= 0.0
		|| initial.position.y <= 0.0 || vehicle.dryMass <= 0.0 || initial.propellantMass < 0.0 || vehicle.seaLevelGravity <= 0.0 || vehicle.dragCoefficient < 0.0
		|| vehicle.seaLevelAirDensity <= 0.0 || vehicle.referenceArea <= 0.0 || vehicle.length <= 0.0 || vehicle.radius <= 0.0 || vehicle.engineArm <= 0.0
		|| vehicle.normalForceSlope < 0.0 || vehicle.windScaleHeight <= 0.0) { cerr << "Invalid engine, vehicle, or environment values.\n"; return 1; }
	return Simulator::run(vehicle, engine, initial, targetX);
}

#if 0
int main() {
	double pathDistance = 0.0;
	double fuelConsumed = 0.0;

	// Full-throttle engine values; transient timing values are illustrative, not Merlin specifications.
	double FuelConsumptionRate = 0.0, ExhaustVelocity = 0.0, exitPressure = 0.0, seaLevelPressure = 0.0, exitArea = 0.0;
	double minimumThrottle = 0.0, ignitionDelay = 0.0, throttleRampTime = 0.0;
	cout << "Enter Maximum Fuel Flow (kg/s), Exhaust Velocity (m/s), Exit Pressure (Pa), Sea-Level Pressure (Pa), Exit Area (m^2), Minimum Throttle (fraction), Ignition Delay (s), Throttle Ramp Time (s): ";
	if (!(cin >> FuelConsumptionRate >> ExhaustVelocity >> exitPressure >> seaLevelPressure >> exitArea >> minimumThrottle >> ignitionDelay >> throttleRampTime)) {
		cerr << "Invalid engine input.\n";
		return 1;
	}

	ThrustEngine engine(FuelConsumptionRate, ExhaustVelocity, exitPressure, exitArea, minimumThrottle, ignitionDelay, throttleRampTime);

	// x is horizontal (right positive); y is altitude (up positive).
	Vec2 position{}, velocity{};
	double dryMass = 0.0, propellantMass = 0.0, gravity = 0.0, DragCoefficient = 0.0, seaLevelAirDensity = 0.0, referenceArea = 0.0, targetLandingX = 0.0;
	cout << "Enter Initial X (m), Altitude (m), Horizontal Velocity (m/s), Vertical Velocity (m/s), Dry Mass (kg), Propellant Mass (kg), Gravity (m/s^2), Drag Coefficient, Sea-Level Air Density (kg/m^3), Reference Area (m^2), Target Landing X (m): ";
	if (!(cin >> position.x >> position.y >> velocity.x >> velocity.y >> dryMass >> propellantMass >> gravity >> DragCoefficient >> seaLevelAirDensity >> referenceArea >> targetLandingX)) {
		cerr << "Invalid simulation input.\n";
		return 1;
	}
	if (position.y <= 0.0 || dryMass <= 0.0 || propellantMass < 0.0 || gravity <= 0.0 || FuelConsumptionRate <= 0.0 || ExhaustVelocity <= 0.0 || exitArea < 0.0 || seaLevelPressure <= 0.0 || DragCoefficient < 0.0 || seaLevelAirDensity <= 0.0 || referenceArea < 0.0 || minimumThrottle < 0.0 || minimumThrottle > 1.0 || ignitionDelay < 0.0 || throttleRampTime <= 0.0 || engine.getMaxThrust(seaLevelPressure) <= 0.0) {
		cerr << "Invalid parameters: minimum throttle must be in [0,1], ignition delay non-negative, ramp time positive, and other physical values valid.\n";
		return 1;
	}

	const double maximumTiltDegrees = 25.0;
	const double maximumTiltRateDegrees = 20.0;
	const double maximumHorizontalAcceleration = 6.0;
	const double horizontalPositionGain = 0.04;
	const double horizontalVelocityGain = 0.40;
	const double maximumDescentSpeed = 10.0;
	const double brakingAcceleration = 1.0;
	const double verticalVelocityGain = 2.0;
	const double maxTouchdownSpeed = 5.0;
	const double maxSimulationTime = 3600.0;
	const double dt = 0.01;
	const double radiansPerDegree = std::acos(-1.0) / 180.0;
	const double maximumTiltRadians = maximumTiltDegrees * radiansPerDegree;
	const double maximumTiltRateRadians = maximumTiltRateDegrees * radiansPerDegree;
	SimulationState state{ position, velocity, propellantMass };
	double currentTime = 0.0;
	double thrustAngleRadians = 0.0;
	double nextConsoleReportTime = 0.0;

	ofstream csvFile("trajectory.csv");
	if (!csvFile) {
		cerr << "Could not open trajectory.csv for writing.\n";
		return 1;
	}
	csvFile << "time_s,x_m,y_m,vx_mps,vy_mps,speed_mps,throttle_average,tilt_deg,mass_kg,propellant_kg,ax_mps2,ay_mps2,gravity_mps2,engine_ignited\n";
	csvFile << std::setprecision(10);
	StateDerivative initialDerivative = getStateDerivative(state, dryMass, gravity, DragCoefficient, seaLevelAirDensity, referenceArea, seaLevelPressure, engine, 0.0, 0.0);
	csvFile << 0.0 << ',' << position.x << ',' << position.y << ',' << velocity.x << ',' << velocity.y << ','
		<< std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y) << ',' << 0.0 << ',' << 0.0 << ','
		<< dryMass + propellantMass << ',' << propellantMass << ',' << initialDerivative.velocity.x << ',' << initialDerivative.velocity.y
		<< ',' << getGravityAtAltitude(gravity, position.y) << ',' << 0 << '\n';

	bool landed = false;
	while (state.position.y > 0.0 && currentTime < maxSimulationTime) {
		Vec2 currentPosition = state.position;
		Vec2 currentVelocity = state.velocity;
		double currentMass = dryMass + state.propellantMass;
		double ambientPressure = getAtmosphereValue(seaLevelPressure, currentPosition.y);
		double airDensity = getAtmosphereValue(seaLevelAirDensity, currentPosition.y);
		double speed = std::sqrt(currentVelocity.x * currentVelocity.x + currentVelocity.y * currentVelocity.y);
		double dragFactor = -0.5 * DragCoefficient * airDensity * referenceArea * speed / currentMass;
		Vec2 dragAcceleration{ dragFactor * currentVelocity.x, dragFactor * currentVelocity.y };
		double gravityAtAltitude = getGravityAtAltitude(gravity, currentPosition.y);

		double targetVerticalVelocity = -std::min(maximumDescentSpeed, std::sqrt(2.0 * brakingAcceleration * currentPosition.y));
		double desiredHorizontalAcceleration = horizontalPositionGain * (targetLandingX - currentPosition.x) - horizontalVelocityGain * currentVelocity.x;
		desiredHorizontalAcceleration = std::max(-maximumHorizontalAcceleration, std::min(maximumHorizontalAcceleration, desiredHorizontalAcceleration));
		double desiredVerticalAcceleration = verticalVelocityGain * (targetVerticalVelocity - currentVelocity.y);
		double requestedThrustX = currentMass * (desiredHorizontalAcceleration - dragAcceleration.x);
		double requestedThrustY = currentMass * (desiredVerticalAcceleration + gravityAtAltitude - dragAcceleration.y);
		if (requestedThrustY < 0.0) {
			requestedThrustX = 0.0;
			requestedThrustY = 0.0;
		}
		double desiredAngle = std::atan2(requestedThrustX, std::max(0.0, requestedThrustY));
		desiredAngle = std::max(-maximumTiltRadians, std::min(maximumTiltRadians, desiredAngle));
		double angleChange = desiredAngle - thrustAngleRadians;
		angleChange = std::max(-maximumTiltRateRadians * dt, std::min(maximumTiltRateRadians * dt, angleChange));
		thrustAngleRadians += angleChange;

		double verticalThrustFraction = std::cos(thrustAngleRadians);
		double requestedThrust = requestedThrustY > 0.0 ? requestedThrustY / verticalThrustFraction : 0.0;
		double maximumThrust = engine.getMaxThrust(ambientPressure);
		double requestedThrottle = std::max(0.0, std::min(1.0, requestedThrust / maximumThrust));
		if (requestedThrottle > 0.0 && requestedThrottle < engine.getMinimumThrottle()) {
			requestedThrottle = 0.0;
		}
		if (state.propellantMass <= 0.0) {
			requestedThrottle = 0.0;
		}

		double throttle = engine.advanceThrottle(requestedThrottle, dt);
		double maxFuelFlow = engine.getFuelConsumptionRate(1.0);
		double maximumFuelLimitedThrottle = state.propellantMass / (maxFuelFlow * dt);
		if (throttle > maximumFuelLimitedThrottle) {
			throttle = maximumFuelLimitedThrottle;
			engine.shutdown();
		}

		StateDerivative startDerivative = getStateDerivative(state, dryMass, gravity, DragCoefficient, seaLevelAirDensity, referenceArea, seaLevelPressure, engine, throttle, thrustAngleRadians);
		SimulationState nextState = advanceRungeKutta4(state, dt, dryMass, gravity, DragCoefficient, seaLevelAirDensity, referenceArea, seaLevelPressure, engine, throttle, thrustAngleRadians);

		double stepFraction = 1.0;
		if (nextState.position.y <= 0.0) {
			stepFraction = currentPosition.y / (currentPosition.y - nextState.position.y);
			nextState.position.x = currentPosition.x + (nextState.position.x - currentPosition.x) * stepFraction;
			nextState.position.y = 0.0;
			nextState.velocity.x = currentVelocity.x + (nextState.velocity.x - currentVelocity.x) * stepFraction;
			nextState.velocity.y = currentVelocity.y + (nextState.velocity.y - currentVelocity.y) * stepFraction;
			nextState.propellantMass = std::max(0.0, state.propellantMass - engine.getFuelConsumptionRate(throttle) * dt * stepFraction);
			landed = true;
		}

		double fuelUsed = state.propellantMass - nextState.propellantMass;
		fuelConsumed += fuelUsed;
		pathDistance += std::sqrt((nextState.position.x - currentPosition.x) * (nextState.position.x - currentPosition.x) + (nextState.position.y - currentPosition.y) * (nextState.position.y - currentPosition.y));
		currentTime += dt * stepFraction;
		state = nextState;
		state.propellantMass = std::max(0.0, state.propellantMass);
		double currentSpeed = std::sqrt(state.velocity.x * state.velocity.x + state.velocity.y * state.velocity.y);
		csvFile << currentTime << ',' << state.position.x << ',' << state.position.y << ',' << state.velocity.x << ',' << state.velocity.y << ','
			<< currentSpeed << ',' << throttle << ',' << thrustAngleRadians / radiansPerDegree << ',' << dryMass + state.propellantMass << ','
			<< state.propellantMass << ',' << startDerivative.velocity.x << ',' << startDerivative.velocity.y << ','
			<< gravityAtAltitude << ',' << (throttle > 0.0 ? 1 : 0) << '\n';
		if (!csvFile) {
			cerr << "Failed while writing trajectory.csv.\n";
			return 1;
		}

		if (landed || currentTime >= nextConsoleReportTime) {
			cout << "Time: " << currentTime << " s | Position: (" << state.position.x << ", " << state.position.y
				<< ") m | Velocity: (" << state.velocity.x << ", " << state.velocity.y << ") m/s | Speed: " << currentSpeed
				<< " m/s | Throttle (step average): " << throttle * 100.0 << "% | Engine tilt: " << thrustAngleRadians / radiansPerDegree
				<< " deg | Ignition: " << (throttle > 0.0 ? "on" : "off")
				<< " | Mass: " << dryMass + state.propellantMass << " kg | Propellant: " << state.propellantMass << " kg\n";
			nextConsoleReportTime = std::floor(currentTime) + 1.0;
		}
		if (landed) {
			break;
		}
	}

	Vec2 finalPosition = state.position;
	Vec2 finalVelocity = state.velocity;
	double finalSpeed = std::sqrt(finalVelocity.x * finalVelocity.x + finalVelocity.y * finalVelocity.y);
	if (!landed) {
		cout << "Simulation stopped before ground contact." << endl;
	}
	else if (finalSpeed <= maxTouchdownSpeed) {
		cout << "Soft touchdown within the assumed 5 m/s limit." << endl;
	}
	else {
		cout << "Ground contact, but touchdown speed exceeds the assumed 5 m/s limit." << endl;
	}
	cout << "Landing speed: " << finalSpeed << " m/s" << endl;
	cout << "Total elapsed time: " << currentTime << " s" << endl;
	cout << "Final position: (" << finalPosition.x << ", " << finalPosition.y << ") m" << endl;
	cout << "Final velocity: (" << finalVelocity.x << ", " << finalVelocity.y << ") m/s" << endl;
	cout << "Total path distance: " << pathDistance << " m" << endl;
	cout << "Total fuel consumed: " << fuelConsumed << " kg" << endl;
	cout << "Remaining propellant: " << state.propellantMass << " kg" << endl;
	csvFile.close();
	if (!csvFile) {
		cerr << "Failed to finalize trajectory.csv.\n";
		return 1;
	}
	cout << "Trajectory data written to trajectory.csv." << endl;
	return 0;
}
#endif
