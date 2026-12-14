// Trajectory optimizer cikitisini PX4'e beslemek icin ara katman.
//
// Problem: optimizer sana genelde 10-20 Hz'de ayrik ornekler verir (min-snap, MPC,
// CHOMP, ne kullaniyorsan). PX4'e 50-100 Hz gerekiyor. Aradaki yeniden ornekleme
// naif yapilirsa pozisyon/hiz/ivme TUTARLILIGI bozulur ve feedforward, duzeltilecek
// hatanin kendisini uretmeye baslar.
//
// Cozum: QUINTIC HERMITE interpolasyon. Iki dugum arasinda 5. derece polinom kurar;
// katsayilar her iki uctaki p, v, a ile tam belirlenir (6 bilinmeyen, 6 kosul).
// Sonuc: dugumlerde p/v/a AYNEN korunur, aralarda ise v = dp/dt ve a = dv/dt
// ozdes olarak saglanir. Yani ne yaparsan yap tutarlilik bozulmaz.
//
// Lineer interpolasyon KULLANMA: pozisyonu lineer interpole edip hizi ayri lineer
// interpole edersen, hiz artik pozisyonun turevi degildir -> ff yorungeyi iter.

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace move_drone {

struct TrajectoryPoint {
    double t{0.0};                              // yorunge basindan itibaren [s]
    std::array<double, 3> position{0, 0, 0};    // [m]
    std::array<double, 3> velocity{0, 0, 0};    // [m/s]
    std::array<double, 3> acceleration{0, 0, 0};// [m/s^2]
    double yaw{0.0};                            // [rad]
    double yawRate{0.0};                        // [rad/s]
};

struct FeasibilityReport {
    double maxSpeed{0.0};
    double maxAcceleration{0.0};
    double maxYawRate{0.0};
    double worstConsistencyError{0.0};  // |v_verilen - dp/dt| en kotu deger [m/s]
    std::size_t worstConsistencyIndex{0};
    bool consistent{true};
};

class TrajectoryBuffer {
    public:
        void clear() { points.clear(); }
        bool empty() const { return points.empty(); }
        std::size_t size() const { return points.size(); }
        double duration() const { return points.empty() ? 0.0 : points.back().t; }

        void addPoint(const TrajectoryPoint &p) { points.push_back(p); }

        // Optimizer ENU (ROS standardi) veriyorsa PX4'in NED'ine cevir.
        // ENU->NED: x_ned = y_enu, y_ned = x_enu, z_ned = -z_enu
        // Turevler ayni donusume tabi (lineer donusum), yaw ise yaw_ned = pi/2 - yaw_enu.
        // Bunu ATLAMAK en sik yapilan hata: yorunge dogru ama eksenler takla atmis olur.
        void convertEnuToNed() {
            for (auto &p : points) {
                swapEnuNed(p.position);
                swapEnuNed(p.velocity);
                swapEnuNed(p.acceleration);
                p.yaw     = M_PI_2 - p.yaw;
                p.yawRate = -p.yawRate;
            }
        }

        // Herhangi bir t icin p/v/a uret. t araliktan tasarsa uc noktaya kilitlenir
        // (yorunge bitince son noktada asili kal - devam ettirmek tehlikeli).
        TrajectoryPoint sample(double t) const {
            if (points.empty()) return TrajectoryPoint{};
            if (t <= points.front().t) return points.front();
            if (t >= points.back().t) return holdAt(points.back());

            // ilerleyen t icin dogrusal arama yeterli, ama binary search daha guvenli
            std::size_t i = findSegment(t);
            return interpolate(points[i], points[i + 1], t);
        }

        // Ucmadan ONCE cagir. Iki sey yapar:
        //  1) hiz/ivme/yaw-hizi tepe degerlerini cikarir -> arac limitleriyle karsilastir
        //  2) verilen hizin gercekten pozisyonun turevi olup olmadigini dogrular
        // (2) optimizer'in cikitisinda hata varsa ya da birim/isaret karistiysa yakalar.
        FeasibilityReport check() const {
            FeasibilityReport r{};
            if (points.size() < 2) return r;

            for (std::size_t i = 0; i < points.size(); ++i) {
                const auto &p = points[i];
                r.maxSpeed        = std::max(r.maxSpeed, norm(p.velocity));
                r.maxAcceleration = std::max(r.maxAcceleration, norm(p.acceleration));
                r.maxYawRate      = std::max(r.maxYawRate, std::abs(p.yawRate));

                // merkezi fark ile dp/dt, verilen v ile karsilastir
                if (i > 0 && i + 1 < points.size()) {
                    const double dt = points[i + 1].t - points[i - 1].t;
                    if (dt > 1e-9) {
                        double err = 0.0;
                        for (int k = 0; k < 3; ++k) {
                            const double fd = (points[i + 1].position[k] - points[i - 1].position[k]) / dt;
                            err += (fd - p.velocity[k]) * (fd - p.velocity[k]);
                        }
                        err = std::sqrt(err);
                        if (err > r.worstConsistencyError) {
                            r.worstConsistencyError = err;
                            r.worstConsistencyIndex = i;
                        }
                    }
                }
            }

            // esik: tepe hizin %5'i. Merkezi fark O(dt^2) hata yapar, birebir sifir beklenmez.
            r.consistent = r.worstConsistencyError < std::max(0.05 * r.maxSpeed, 0.05);
            return r;
        }

    private:
        static void swapEnuNed(std::array<double, 3> &v) {
            const double e = v[0], n = v[1], u = v[2];
            v[0] = n; v[1] = e; v[2] = -u;
        }

        static double norm(const std::array<double, 3> &v) {
            return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        }

        // Yorunge bitiminde: son pozisyonda dur, hiz/ivme sifir.
        static TrajectoryPoint holdAt(const TrajectoryPoint &last) {
            TrajectoryPoint p = last;
            p.velocity     = {0, 0, 0};
            p.acceleration = {0, 0, 0};
            p.yawRate      = 0.0;
            return p;
        }

        std::size_t findSegment(double t) const {
            std::size_t lo = 0, hi = points.size() - 1;
            while (hi - lo > 1) {
                const std::size_t mid = (lo + hi) / 2;
                (points[mid].t <= t ? lo : hi) = mid;
            }
            return lo;
        }

        // Quintic Hermite: h(s) katsayilari, s = (t - t0) / T  in [0,1]
        // p(s) = a0 + a1 s + a2 s^2 + a3 s^3 + a4 s^4 + a5 s^5
        // Kosullar: p(0),p'(0),p''(0) = p0,v0*T,a0*T^2  ve p(1),p'(1),p''(1) = p1,v1*T,a1*T^2
        static TrajectoryPoint interpolate(const TrajectoryPoint &p0, const TrajectoryPoint &p1, double t) {
            const double T = p1.t - p0.t;
            if (T <= 1e-9) return p0;

            const double s = (t - p0.t) / T;
            TrajectoryPoint out{};
            out.t = t;

            for (int k = 0; k < 3; ++k) {
                // olcekli sinir kosullari (s uzayinda calisiyoruz)
                const double y0 = p0.position[k], y1 = p1.position[k];
                const double d0 = p0.velocity[k] * T, d1 = p1.velocity[k] * T;
                const double s0 = p0.acceleration[k] * T * T, s1 = p1.acceleration[k] * T * T;

                const double c0 = y0;
                const double c1 = d0;
                const double c2 = 0.5 * s0;
                const double c3 = 10.0 * (y1 - y0) - 6.0 * d0 - 4.0 * d1 - 1.5 * s0 + 0.5 * s1;
                const double c4 = -15.0 * (y1 - y0) + 8.0 * d0 + 7.0 * d1 + 1.5 * s0 - 1.0 * s1;
                const double c5 = 6.0 * (y1 - y0) - 3.0 * d0 - 3.0 * d1 - 0.5 * s0 + 0.5 * s1;

                const double s2 = s * s, s3 = s2 * s, s4 = s3 * s, s5 = s4 * s;

                out.position[k] = c0 + c1 * s + c2 * s2 + c3 * s3 + c4 * s4 + c5 * s5;
                // ANALITIK turevler -> tutarlilik garantili. Zincir kurali icin /T ve /T^2.
                out.velocity[k] = (c1 + 2 * c2 * s + 3 * c3 * s2 + 4 * c4 * s3 + 5 * c5 * s4) / T;
                out.acceleration[k] = (2 * c2 + 6 * c3 * s + 12 * c4 * s2 + 20 * c5 * s3) / (T * T);
            }

            // yaw'i kisa yoldan interpole et (pi sinirinda atlamasin)
            const double dyaw = wrapPi(p1.yaw - p0.yaw);
            out.yaw     = wrapPi(p0.yaw + dyaw * s);
            out.yawRate = p0.yawRate + (p1.yawRate - p0.yawRate) * s;
            return out;
        }

        static double wrapPi(double a) {
            while (a > M_PI)  a -= 2.0 * M_PI;
            while (a < -M_PI) a += 2.0 * M_PI;
            return a;
        }

        std::vector<TrajectoryPoint> points;
};

}  // namespace move_drone
