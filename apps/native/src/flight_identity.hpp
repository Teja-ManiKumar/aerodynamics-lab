#pragma once
#include "lab/flight_rk4.hpp"

namespace aerolab {
struct LiveEvidenceSummary;
bool load_flight_telemetry(const std::string &json, const std::string &input_sha256, LiveEvidenceSummary &summary);
std::string flight_digest(const lab::MultirotorSimConfig &x);
std::string flight_digest(const lab::FixedWingSimConfig &x);
std::string flight_digest(const lab::CoupledMultirotorConfig &x);
std::string flight_digest(const lab::RigidBodyDynamicsConfig &x);
std::string flight_digest(const lab::MultirotorSimStepResult &x);
std::string flight_digest(const lab::CoupledMultirotorResult &x);
std::string flight_digest(const lab::RigidBodyDynamicsResult &x);
} // namespace aerolab
