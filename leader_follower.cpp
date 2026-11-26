// Leader-follower in PX4 offboard mode (SITL, two drones), MAVSDK C++ v4.
//
// Usage: ./leader_follower [log.csv] [KP] [LEAD_S]
//   e.g. ./leader_follower kp08_lead0.csv 0.8 0
//   Defaults: follow_log.csv, cfg::KP, cfg::LEAD_S
//
// Leader (PX4 instance 1) flies a 20 x 20 m square with normal goto commands.
// Follower (PX4 instance 2) runs in offboard mode and, RATE_HZ times per
// second, commands a velocity that holds a fixed offset from the leader:
//
//     v_cmd = v_leader + KP * ((p_leader + offset) - p_follower)
//
// - v_leader (feed-forward) makes the follower keep up without lagging behind.
// - KP * error (P control) pulls it back onto its slot when it drifts.
//
// Positions come from GPS (lat/lon/alt), not local NED, because each PX4
// instance has its own local origin at its own spawn point.
//
// Threads: MAVSDK delivers telemetry callbacks on its own thread and they
// write into a mutex-protected Track. The leader's mission runs in a
// std::thread. The control loop runs on the main thread at a fixed rate.

#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/action/action.hpp>
#include <mavsdk/plugins/offboard/offboard.hpp>
#include <mavsdk/plugins/telemetry/telemetry.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <thread>
#include <utility>

using namespace mavsdk;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

struct Vec3 {
    double n{}, e{}, d{};  // north, east, down (m or m/s)

    Vec3 operator+(const Vec3& o) const { return {n + o.n, e + o.e, d + o.d}; }
    Vec3 operator-(const Vec3& o) const { return {n - o.n, e - o.e, d - o.d}; }
    Vec3 operator*(double k) const { return {n * k, e * k, d * k}; }
    double norm() const { return std::sqrt(n * n + e * e + d * d); }
    double norm_h() const { return std::hypot(n, e); }
};

struct GeoPoint {
    double lat{}, lon{}, alt{};  // degrees, degrees, metres AMSL
};

constexpr double EARTH_R = 6'378'137.0;
constexpr double DEG2RAD = std::numbers::pi / 180.0;

// Vector from a to b in metres (NED). Flat-earth, fine over a few hundred metres.
Vec3 ned_delta(const GeoPoint& a, const GeoPoint& b)
{
    return {
        (b.lat - a.lat) * DEG2RAD * EARTH_R,
        (b.lon - a.lon) * DEG2RAD * EARTH_R * std::cos(a.lat * DEG2RAD),
        -(b.alt - a.alt),
    };
}

GeoPoint offset_geo(const GeoPoint& p, double north, double east)
{
    return {
        p.lat + north / EARTH_R / DEG2RAD,
        p.lon + east / (EARTH_R * std::cos(p.lat * DEG2RAD)) / DEG2RAD,
        p.alt,
    };
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

namespace cfg {
// PX4's default onboard link has no partner IP in this PX4 build and sends
// nothing, so each instance needs an extra link with -t 127.0.0.1 (see README):
//   T1 pxh> mavlink start -x -u 14691 -r 4000000 -f -m onboard -o 14641 -t 127.0.0.1
//   T2 pxh> mavlink start -x -u 14692 -r 4000000 -f -m onboard -o 14642 -t 127.0.0.1
constexpr const char* LEADER_URL = "udpin://0.0.0.0:14641";
constexpr const char* FOLLOWER_URL = "udpin://0.0.0.0:14642";
constexpr uint32_t LEADER_SYSID = 2;    // PX4 -i 1 -> system ID 2
constexpr uint32_t FOLLOWER_SYSID = 3;  // PX4 -i 2 -> system ID 3

constexpr float ALT = 5.0f;           // m above takeoff
constexpr double KP = 2.5;            // 1/s, position gain (default)
// Predict both drones LEAD_S seconds ahead before computing the error, to make
// up for telemetry delay and the follower's response lag. The extra term is
// (v_leader - v_follower) * LEAD_S: zero at steady cruise, active only when
// the leader speeds up or brakes. 0.0 = plain P control (baseline).
constexpr double LEAD_S = 0.3;        // s (default)
constexpr float LEADER_SPEED = 3.0f;  // m/s
constexpr double MAX_H_SPEED = 8.0;   // m/s, follower horizontal limit
constexpr double MAX_V_SPEED = 2.0;   // m/s, follower vertical limit
constexpr double MIN_SEP = 2.0;       // m, follower backs off if closer than this
constexpr auto STALE = 1s;            // follower hovers if leader data is older
constexpr double RATE_HZ = 20.0;      // control loop rate (PX4 needs > 2 Hz)
constexpr const char* LOG_FILE = "follow_log.csv";

// Fixed slot relative to the leader (north, east, down) in metres.
// With USE_FIXED_OFFSET = false the follower keeps the spacing it spawned with.
constexpr bool USE_FIXED_OFFSET = false;
constexpr Vec3 FIXED_OFFSET{-5.0, 0.0, 0.0};
}  // namespace cfg

// ---------------------------------------------------------------------------
// Ctrl+C handling: first press lands both drones, second press kills.
// ---------------------------------------------------------------------------

std::atomic<bool> g_abort{false};

extern "C" void on_sigint(int)
{
    g_abort = true;
    std::signal(SIGINT, SIG_DFL);
}

// Poll pred every 100 ms until it is true, the timeout runs out, or Ctrl+C.
template <typename Pred>
bool wait_until(Pred pred, Clock::duration timeout)
{
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline && !g_abort) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(100ms);
    }
    return false;
}

void sleep_abortable(Clock::duration d)
{
    wait_until([] { return false; }, d);
}

// ---------------------------------------------------------------------------
// Telemetry shared between MAVSDK's callback thread and our threads
// ---------------------------------------------------------------------------

struct Snapshot {
    bool valid{false};
    GeoPoint pos{};
    double rel_alt{};
    Vec3 vel{};
    double heading_deg{};
    Clock::time_point stamp{};
};

class Track {
public:
    void set_position(const Telemetry::Position& p)
    {
        std::lock_guard lock(mutex_);
        s_.pos = {p.latitude_deg, p.longitude_deg, p.absolute_altitude_m};
        s_.rel_alt = p.relative_altitude_m;
        s_.stamp = Clock::now();
        s_.valid = true;
    }

    void set_velocity(const Telemetry::VelocityNed& v)
    {
        std::lock_guard lock(mutex_);
        s_.vel = {v.north_m_s, v.east_m_s, v.down_m_s};
    }

    void set_heading(double deg)
    {
        std::lock_guard lock(mutex_);
        s_.heading_deg = deg;
    }

    Snapshot get() const
    {
        std::lock_guard lock(mutex_);
        return s_;
    }

private:
    mutable std::mutex mutex_;
    Snapshot s_;
};

struct Drone {
    Drone(std::string n, std::shared_ptr<System> s) :
        name(std::move(n)),
        system(std::move(s)),
        action(system),
        telemetry(system),
        offboard(system)
    {}

    std::string name;
    std::shared_ptr<System> system;
    Action action;
    Telemetry telemetry;
    Offboard offboard;
    std::shared_ptr<Track> track = std::make_shared<Track>();
};

// ---------------------------------------------------------------------------
// Setup and flight helpers
// ---------------------------------------------------------------------------

std::shared_ptr<System> wait_for_system(Mavsdk& mavsdk, uint32_t sysid, Clock::duration timeout)
{
    std::shared_ptr<System> found;
    wait_until(
        [&] {
            for (auto& s : mavsdk.systems()) {
                if (s->has_autopilot() && s->get_system_id() == sysid) {
                    found = s;
                    return true;
                }
            }
            return false;
        },
        timeout);
    return found;
}

bool setup(Drone& d)
{
    for (auto r : {d.telemetry.set_rate_position(cfg::RATE_HZ),
                   d.telemetry.set_rate_velocity_ned(cfg::RATE_HZ)}) {
        if (r != Telemetry::Result::Success) {
            std::cout << d.name << ": could not set telemetry rate (" << r << "), using default\n";
        }
    }

    // Capture the shared_ptr by value: MAVSDK may still run a queued
    // callback after we stop caring about it.
    auto track = d.track;
    d.telemetry.subscribe_position([track](Telemetry::Position p) { track->set_position(p); });
    d.telemetry.subscribe_velocity_ned(
        [track](Telemetry::VelocityNed v) { track->set_velocity(v); });
    d.telemetry.subscribe_heading(
        [track](Telemetry::Heading h) { track->set_heading(h.heading_deg); });

    const bool ok = wait_until(
        [&] {
            const auto h = d.telemetry.health();
            return h.is_global_position_ok && h.is_home_position_ok && d.track->get().valid;
        },
        60s);
    std::cout << d.name << (ok ? " ready\n" : " not ready (no GPS or home position)\n");
    return ok;
}

bool takeoff(Drone& d)
{
    if (auto r = d.action.set_takeoff_altitude(cfg::ALT); r != Action::Result::Success) {
        std::cout << d.name << ": set takeoff altitude failed (" << r << ")\n";
    }
    if (auto r = d.action.arm(); r != Action::Result::Success) {
        std::cout << d.name << ": arm failed (" << r << ")\n";
        return false;
    }
    if (auto r = d.action.takeoff(); r != Action::Result::Success) {
        std::cout << d.name << ": takeoff failed (" << r << ")\n";
        return false;
    }
    return true;
}

void land_both(Drone& a, Drone& b)
{
    std::cout << "Landing\n";
    a.action.land();
    b.action.land();
}

// Runs in its own thread. Sets `done` when the square is finished.
void fly_leader(Drone& leader, GeoPoint start, std::atomic<bool>& done)
{
    if (auto r = leader.action.set_current_speed(cfg::LEADER_SPEED);
        r != Action::Result::Success) {
        std::cout << "Leader: could not set speed (" << r << "), using PX4 default\n";
    }

    const std::array<std::pair<double, double>, 4> square{{{20, 0}, {20, 20}, {0, 20}, {0, 0}}};
    const double alt = start.alt + cfg::ALT;

    for (const auto& [north, east] : square) {
        if (g_abort) {
            break;
        }
        GeoPoint target = offset_geo(start, north, east);
        target.alt = alt;

        std::cout << "Leader -> N" << north << " E" << east << "\n";
        if (auto r = leader.action.goto_location(target.lat, target.lon, float(alt), 0.0f);
            r != Action::Result::Success) {
            std::cout << "Leader: goto failed (" << r << ")\n";
            break;
        }

        wait_until(
            [&] { return ned_delta(leader.track->get().pos, target).norm_h() < 1.0; }, 40s);
        sleep_abortable(2s);
    }

    sleep_abortable(3s);  // let the follower settle before we stop
    done = true;
}

// Control loop. Runs on the main thread until the leader is done or Ctrl+C.
void follow(
    Drone& follower,
    const Track& leader_track,
    Vec3 offset,
    const std::atomic<bool>& done,
    const std::string& log_file,
    double kp,
    double lead_s)
{
    std::ofstream log(log_file);
    log << "t,err_n,err_e,err_d,vn,ve,vd\n" << std::fixed << std::setprecision(3);

    const auto period =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / cfg::RATE_HZ));
    const auto t0 = Clock::now();
    auto next = t0;
    auto last_print = t0 - 1s;

    while (!done && !g_abort) {
        const auto now = Clock::now();
        const Snapshot L = leader_track.get();
        const Snapshot F = follower.track->get();

        constexpr double nan = std::numeric_limits<double>::quiet_NaN();
        Vec3 cmd{};
        Vec3 err{nan, nan, nan};
        double yaw = F.heading_deg;
        std::string state;

        if (!L.valid || !F.valid || now - L.stamp > cfg::STALE) {
            state = "LEADER LOST, hovering";  // cmd stays zero
        } else {
            const Vec3 to_leader = ned_delta(F.pos, L.pos);
            err = to_leader + offset;  // true slot error (this is what gets logged)
            const Vec3 ctrl_err = err + (L.vel - F.vel) * lead_s;
            cmd = L.vel + ctrl_err * kp;
            state = "following";

            const double dist = std::max(to_leader.norm(), 1e-3);
            if (dist < cfg::MIN_SEP) {
                // Too close: move straight away from the leader at 1 m/s
                cmd.n = -to_leader.n / dist;
                cmd.e = -to_leader.e / dist;
                state = "TOO CLOSE, backing off";
            }

            const double h = cmd.norm_h();
            if (h > cfg::MAX_H_SPEED) {
                cmd.n *= cfg::MAX_H_SPEED / h;
                cmd.e *= cfg::MAX_H_SPEED / h;
            }
            cmd.d = std::clamp(cmd.d, -cfg::MAX_V_SPEED, cfg::MAX_V_SPEED);
            yaw = L.heading_deg;
        }

        Offboard::VelocityNedYaw sp{};
        sp.north_m_s = float(cmd.n);
        sp.east_m_s = float(cmd.e);
        sp.down_m_s = float(cmd.d);
        sp.yaw_deg = float(yaw);
        follower.offboard.set_velocity_ned(sp);

        const double t = std::chrono::duration<double>(now - t0).count();
        log << t << ',' << err.n << ',' << err.e << ',' << err.d << ',' << cmd.n << ','
            << cmd.e << ',' << cmd.d << '\n';

        if (now - last_print >= 1s) {
            std::cout << "[" << state << "] horizontal error " << std::fixed
                      << std::setprecision(2) << err.norm_h() << " m, cmd " << cmd.norm_h()
                      << " m/s\n";
            last_print = now;
        }

        next += period;
        std::this_thread::sleep_until(next);
    }
}

// ---------------------------------------------------------------------------

int main(int argc, char** argv)
{
    const std::string log_file = argc > 1 ? argv[1] : cfg::LOG_FILE;
    const double kp = argc > 2 ? std::stod(argv[2]) : cfg::KP;
    const double lead_s = argc > 3 ? std::stod(argv[3]) : cfg::LEAD_S;
    if (kp <= 0.0 || kp > 5.0 || lead_s < 0.0 || lead_s > 2.0) {
        std::cerr << "KP must be in (0, 5] and LEAD_S in [0, 2]\n";
        return 1;
    }

    std::signal(SIGINT, on_sigint);

    // Mavsdk must be declared first so it is destroyed last.
    Mavsdk mavsdk{Mavsdk::Configuration{ComponentType::GroundStation}};

    for (const char* url : {cfg::LEADER_URL, cfg::FOLLOWER_URL}) {
        if (auto r = mavsdk.add_any_connection(url); r != ConnectionResult::Success) {
            std::cerr << "Connection " << url << " failed: " << r << "\n";
            return 1;
        }
    }

    std::cout << "Waiting for both drones...\n";
    auto leader_sys = wait_for_system(mavsdk, cfg::LEADER_SYSID, 20s);
    auto follower_sys = wait_for_system(mavsdk, cfg::FOLLOWER_SYSID, 20s);
    if (!leader_sys || !follower_sys) {
        std::cerr << "Did not find both drones. Systems seen:";
        for (auto& s : mavsdk.systems()) {
            std::cerr << ' ' << s->get_system_id();
        }
        std::cerr << "\nExpected IDs " << cfg::LEADER_SYSID << " and " << cfg::FOLLOWER_SYSID
                  << ". Are both PX4 instances running?\n";
        return 1;
    }

    Drone leader("Leader", leader_sys);
    Drone follower("Follower", follower_sys);
    if (!setup(leader) || !setup(follower)) {
        return 1;
    }
    const GeoPoint leader_start = leader.track->get().pos;

    std::cout << "Taking off\n";
    if (!takeoff(leader) || !takeoff(follower)) {
        land_both(leader, follower);
        return 1;
    }
    const bool airborne = wait_until(
        [&] {
            return leader.track->get().rel_alt > cfg::ALT - 0.5 &&
                   follower.track->get().rel_alt > cfg::ALT - 0.5;
        },
        30s);
    if (!airborne) {
        std::cout << "Did not reach takeoff altitude\n";
        land_both(leader, follower);
        return 1;
    }

    const Vec3 offset = cfg::USE_FIXED_OFFSET ?
                            cfg::FIXED_OFFSET :
                            ned_delta(leader.track->get().pos, follower.track->get().pos);
    std::cout << std::fixed << std::setprecision(1) << "Follower slot relative to leader: N"
              << offset.n << " E" << offset.e << " D" << offset.d << " m\n";

    // PX4 requires a setpoint to be streaming before offboard can start.
    Offboard::VelocityNedYaw hold{};
    hold.yaw_deg = float(follower.track->get().heading_deg);
    follower.offboard.set_velocity_ned(hold);
    if (auto r = follower.offboard.start(); r != Offboard::Result::Success) {
        std::cout << "Offboard start failed (" << r << ")\n";
        land_both(leader, follower);
        return 1;
    }
    std::cout << "Follower in offboard mode\n";

    std::atomic<bool> leader_done{false};
    std::thread leader_thread([&] { fly_leader(leader, leader_start, leader_done); });

    std::cout << "KP " << kp << ", LEAD_S " << lead_s << ", logging to " << log_file
              << "\n";
    follow(follower, *leader.track, offset, leader_done, log_file, kp, lead_s);

    leader_thread.join();
    if (g_abort) {
        std::cout << "\nCtrl+C received\n";
    }
    if (auto r = follower.offboard.stop(); r != Offboard::Result::Success) {
        std::cout << "Offboard stop failed (" << r << ")\n";
    }
    land_both(leader, follower);
    std::cout << "Done. Tracking log written to " << log_file << "\n";
    return 0;
}