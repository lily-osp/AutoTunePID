// Host-side regression tests for AutoTunePID. Public API only; run with test/run.sh.
#include "Arduino.h"
#include "AutoTunePID.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <vector>

uint32_t g_simMillis = 1000U;

using atp::AutoTunePID;
using atp::OperationalMode;
using atp::OscillationMode;
using atp::TuningMethod;

namespace {

int g_checks = 0;
int g_failures = 0;

void check(bool ok, const char* what, double got, double want, double tol)
{
    ++g_checks;
    if (!ok) { ++g_failures; }
    std::printf("  %s %-58s got %10.3f  want %10.3f +/- %.3f\n", ok ? "ok  " : "FAIL", what, got, want, tol);
}

void near(const char* what, double got, double want, double tol)
{
    check(std::fabs(got - want) <= tol, what, got, want, tol); // NaN fails
}

void section(const char* name) { std::printf("%s\n", name); }

// n equal first-order lags (time constant T), gain K, dead time L, ambient offset.
// Integrated at 1 ms; the controller runs every 100 ms.
class Plant {
public:
    Plant(double K, double T, int n, double L = 0.0, double ambient = 0.0)
        : _K(K), _T(T), _ambient(ambient), _x(n, 0.0), _delay(static_cast<size_t>(L * 1000.0 + 0.5), 0.0) {}
    double y() const { return _x.back() + _ambient; }
    void settleAt(double y) { std::fill(_x.begin(), _x.end(), y - _ambient); std::fill(_delay.begin(), _delay.end(), (y - _ambient) / _K); }
    void step(double u)
    {
        for (int i = 0; i < 100; ++i) {
            _delay.push_back(u);
            double in = _K * _delay.front();
            _delay.pop_front();
            for (double& x : _x) {
                const double old = x;
                x += 0.001 * (in - x) / _T;
                in = old;
            }
        }
    }

private:
    double _K, _T, _ambient;
    std::vector<double> _x;
    std::deque<double> _delay;
};

void tick(AutoTunePID& pid, Plant& plant)
{
    g_simMillis += 100U;
    pid.update(static_cast<float>(plant.y()));
    plant.step(pid.getOutput());
}

// Runs until tuning ends; false if it never does (2 simulated hours).
bool tune(AutoTunePID& pid, Plant& plant)
{
    for (int i = 0; i < 72000; ++i) {
        tick(pid, plant);
        if (pid.getOperationalMode() != OperationalMode::Tune) { return true; }
    }
    return false;
}

// Exact ultimate gain/period: phase of the open loop reaches -180 degrees.
void ultimate(double K, double T, int n, double L, double& Ku, double& Tu)
{
    double lo = 1e-6, hi = 1e3;
    for (int i = 0; i < 200; ++i) {
        const double w = 0.5 * (lo + hi);
        ((n * std::atan(w * T) + w * L < M_PI) ? lo : hi) = w;
    }
    Ku = std::pow(1.0 + lo * lo * T * T, n / 2.0) / K;
    Tu = 2.0 * M_PI / lo;
}

double meanTail(AutoTunePID& pid, Plant& plant, int ticks = 20000, int tail = 1000)
{
    double sum = 0.0;
    for (int i = 0; i < ticks; ++i) {
        tick(pid, plant);
        if (i >= ticks - tail) { sum += plant.y(); }
    }
    return sum / tail;
}

// ---------------------------------------------------------------------------

void testUltimateGain()
{
    section("[1] relay test: ultimate gain");
    double Ku, Tu;

    ultimate(1.0, 10.0, 3, 0.0, Ku, Tu);
    for (int steps : { 10, 20, 200 }) {
        AutoTunePID pid(0.0f, 255.0f);
        pid.setSetpoint(127.5f);
        pid.setOscillationSteps(steps);
        pid.setOperationalMode(OperationalMode::Tune);
        Plant plant(1.0, 10.0, 3);
        tune(pid, plant);
        near("three lags: Ku", pid.getKu(), Ku, 0.15 * Ku);
        near("three lags: Tu", pid.getTu(), Tu, 0.05 * Tu);
        near("three lags: Kp = 0.6 Ku (ZN)", pid.getKp(), 0.6 * pid.getKu(), 1e-3);
    }

    // The describing function 4d/(pi a) itself underestimates Ku by ~18% on this plant.
    ultimate(1.0, 20.0, 1, 5.0, Ku, Tu);
    AutoTunePID pid(0.0f, 255.0f);
    pid.setSetpoint(127.5f);
    pid.setOperationalMode(OperationalMode::Tune);
    Plant plant(1.0, 20.0, 1, 5.0);
    tune(pid, plant);
    near("lag + dead time: Ku", pid.getKu(), Ku, 0.25 * Ku);

    // With hysteresis: compare with 4d/(pi a) from an amplitude measured here.
    AutoTunePID hyst(0.0f, 255.0f);
    hyst.setSetpoint(127.5f);
    hyst.setTuningHysteresis(10.0f);
    hyst.setOscillationSteps(100);
    hyst.setOperationalMode(OperationalMode::Tune);
    Plant p(1.0, 10.0, 3);
    std::vector<double> y;
    while (hyst.getOperationalMode() == OperationalMode::Tune && y.size() < 72000U) {
        y.push_back(p.y());
        tick(hyst, p);
    }
    const auto mm = std::minmax_element(y.end() - 1000, y.end());
    const double expected = 4.0 * 127.5 / (M_PI * 0.5 * (*mm.second - *mm.first));
    near("hysteresis 10: Ku = 4d/(pi a)", hyst.getKu(), expected, 0.05 * expected);
}

void testReverseDerivative()
{
    section("[2] Reverse mode mirrors Normal mode, including the D term");
    for (float kd : { 0.0f, 20.0f, 40.0f }) {
        AutoTunePID heat(0.0f, 255.0f), cool(0.0f, 255.0f);
        heat.setManualGains(2.0f, 0.05f, kd);
        cool.setManualGains(2.0f, 0.05f, kd);
        heat.setSetpoint(60.0f);
        cool.setSetpoint(40.0f);
        cool.setOperationalMode(OperationalMode::Reverse);
        Plant hot(1.0, 10.0, 3), cold(-1.0, 10.0, 3, 0.0, 100.0);
        double worst = 0.0;
        for (int i = 0; i < 6000; ++i) {
            g_simMillis += 100U;
            heat.update(static_cast<float>(hot.y()));
            cool.update(static_cast<float>(cold.y()));
            hot.step(heat.getOutput());
            cold.step(cool.getOutput());
            worst = std::max(worst, std::fabs(hot.y() - (100.0 - cold.y())));
        }
        near("max deviation from mirrored response", worst, 0.0, 0.05);
    }

    // Direction check without a plant: input rising at 10/s needs MORE cooling.
    AutoTunePID pid(-1000.0f, 1000.0f);
    pid.setManualGains(0.0f, 0.0f, 2.0f);
    pid.setOperationalMode(OperationalMode::Reverse);
    pid.update(50.0f, 0.1f);
    pid.update(51.0f, 0.1f);
    near("Reverse D output, input rising 10/s, Kd=2", pid.getOutput(), 20.0, 0.01);
    pid.setOperationalMode(OperationalMode::Normal);
    pid.update(52.0f, 0.1f);
    near("Normal D output, input rising 10/s, Kd=2", pid.getOutput(), -20.0, 0.01);
}

void testCoolingTune()
{
    section("[3] auto-tuning a cooling process");
    AutoTunePID heat(0.0f, 255.0f, TuningMethod::TyreusLuyben), cool(0.0f, 255.0f, TuningMethod::TyreusLuyben);
    heat.setSetpoint(60.0f);
    cool.setSetpoint(40.0f);
    heat.setOperationalMode(OperationalMode::Tune);
    cool.setOperationalMode(OperationalMode::Reverse);
    cool.setOperationalMode(OperationalMode::Tune);
    Plant hot(1.0, 10.0, 3), cold(-1.0, 10.0, 3, 0.0, 100.0);
    near("heating: tuning completes", tune(heat, hot), 1.0, 0.0);
    near("cooling: tuning completes", tune(cool, cold), 1.0, 0.0);
    near("cooling Ku equals mirrored heating Ku", cool.getKu(), heat.getKu(), 0.01 * heat.getKu());
    near("cooling Tu equals mirrored heating Tu", cool.getTu(), heat.getTu(), 0.01 * heat.getTu() + 1e-6);
    near("heating returns to Normal", heat.getOperationalMode() == OperationalMode::Normal, 1.0, 0.0);
    near("cooling returns to Reverse", cool.getOperationalMode() == OperationalMode::Reverse, 1.0, 0.0);
    near("cooling loop then holds its setpoint", meanTail(cool, cold), 40.0, 0.5);

    // Starting on the far side of the setpoint must not count the approach as a half-cycle.
    double Ku, Tu;
    ultimate(1.0, 10.0, 3, 0.0, Ku, Tu);
    AutoTunePID above(0.0f, 255.0f);
    above.setSetpoint(127.5f);
    above.setOperationalMode(OperationalMode::Tune);
    Plant p(1.0, 10.0, 3);
    p.settleAt(250.0);
    tune(above, p);
    near("heating started far above setpoint: Ku", above.getKu(), Ku, 0.15 * Ku);
}

void testInputFilterRange()
{
    section("[4] input filter is independent of the output range");
    // Kp=1, wide output: the output shows what the controller sees.
    AutoTunePID adc(0.0f, 255.0f);
    adc.setManualGains(1.0f, 0.0f, 0.0f);
    adc.enableInputFilter(0.5f);
    adc.setSetpoint(700.0f);
    for (int i = 0; i < 100; ++i) { adc.update(600.0f, 0.1f); }
    near("input 600, setpoint 700, output 0..255", adc.getOutput(), 100.0, 0.01);
    adc.setSetpoint(500.0f);
    adc.update(600.0f, 0.1f);
    near("input 600, setpoint 500: heater off", adc.getOutput(), 0.0, 0.01);

    AutoTunePID freezer(0.0f, 255.0f);
    freezer.setManualGains(5.0f, 0.0f, 0.0f);
    freezer.enableInputFilter(0.5f);
    freezer.setSetpoint(-20.0f);
    freezer.setOperationalMode(OperationalMode::Reverse);
    for (int i = 0; i < 100; ++i) { freezer.update(-30.0f, 0.1f); }
    near("input -30, setpoint -20: cooling off", freezer.getOutput(), 0.0, 0.01);

    // The output filter must still respect the output limits (its state starts at 0).
    AutoTunePID out(100.0f, 200.0f);
    out.setManualGains(1.0f, 0.0f, 0.0f);
    out.enableOutputFilter(0.1f);
    out.update(0.0f, 0.1f);
    near("filtered output stays within 100..200", out.getOutput(), 100.0, 0.01);
}

void testAntiWindup()
{
    section("[5] anti-windup: no steady-state offset, bounded overshoot");
    for (float ki : { 0.05f, 0.2f, 1.0f }) {
        for (float setpoint : { 150.0f, 240.0f }) { // 240 needs more than 0.8 * span
            AutoTunePID pid(0.0f, 255.0f);
            pid.setManualGains(1.0f, ki, 0.0f);
            pid.setSetpoint(setpoint);
            Plant plant(1.0, 20.0, 1, ki < 0.5f ? 2.0 : 0.0);
            near("0..255, default threshold: steady state", meanTail(pid, plant), setpoint, 0.5);
        }
    }
    {
        AutoTunePID pid(-100.0f, 100.0f);
        pid.enableAntiWindup(true, 0.0f);
        pid.setManualGains(1.0f, 0.05f, 0.0f);
        pid.setSetpoint(-95.0f);
        Plant plant(1.0, 20.0, 1, 2.0);
        near("-100..100, threshold 0: steady state", meanTail(pid, plant), -95.0, 0.5);
    }
    {
        AutoTunePID pid(100.0f, 200.0f);
        pid.setManualGains(1.0f, 0.05f, 0.0f);
        pid.setSetpoint(190.0f);
        Plant plant(1.0, 20.0, 1, 2.0);
        near("100..200: steady state", meanTail(pid, plant), 190.0, 0.5);
    }

    // Setpoint unreachable for 10 minutes, then reachable: time until the output leaves
    // saturation shows how much was wound up.
    auto recovery = [](bool enable, float threshold) {
        AutoTunePID pid(0.0f, 100.0f);
        pid.enableAntiWindup(enable, threshold);
        pid.setManualGains(1.0f, 0.2f, 0.0f);
        pid.setSetpoint(150.0f);
        Plant plant(1.0, 5.0, 1);
        for (int i = 0; i < 6000; ++i) { tick(pid, plant); }
        pid.setSetpoint(50.0f);
        int n = 0;
        do { tick(pid, plant); ++n; } while (pid.getOutput() >= 100.0f && n < 60000);
        return 0.1 * n;
    };
    const double off = recovery(false, 0.8f);
    check(off > 100.0, "anti-windup off: recovery is slow [s], want >100", off, 100.0, 0.0);
    near("anti-windup on, threshold 0.8: recovery [s]", recovery(true, 0.8f), 0.0, 1.0);
    near("anti-windup on, threshold 0.0: recovery [s]", recovery(true, 0.0f), 0.0, 1.0);

    // The threshold decides how much is wound up during a saturated start-up.
    auto overshoot = [](float threshold) {
        AutoTunePID pid(0.0f, 255.0f);
        pid.enableAntiWindup(true, threshold);
        pid.setManualGains(4.0f, 0.2f, 0.0f);
        pid.setSetpoint(150.0f);
        Plant plant(1.0, 20.0, 1, 2.0);
        double peak = 0.0;
        for (int i = 0; i < 5000; ++i) { tick(pid, plant); peak = std::max(peak, plant.y()); }
        return peak - 150.0;
    };
    near("threshold 0: no windup overshoot", overshoot(0.0f), 0.0, 0.5);
    const double loose = overshoot(0.8f);
    check(loose > 5.0, "threshold 0.8 tolerates more windup, want >5", loose, 5.0, 0.0);

    // An integral wound up while protection was off must be brought back into the output
    // range as soon as protection is enabled, on both sides.
    for (float sign : { 1.0f, -1.0f }) {
        AutoTunePID pid(-100.0f, 100.0f);
        pid.enableAntiWindup(false);
        pid.setManualGains(0.0f, 1.0f, 0.0f);
        pid.setSetpoint(sign * 10.0f);
        for (int i = 0; i < 1000; ++i) { pid.update(0.0f, 0.1f); } // Ki * integral = 1000
        pid.enableAntiWindup(true);
        pid.update(0.0f, 0.1f);
        pid.setSetpoint(sign * -10.0f);
        for (int i = 0; i < 10; ++i) { pid.update(0.0f, 0.1f); } // -10 in 1 s
        near("late enable: contribution cut back to output range", pid.getOutput(), sign * 90.0, 0.1);
    }
}

void testTuningTimeout()
{
    section("[6] tuning timeout");
    // Input never moves: without a timeout the relay stays on for good.
    // Returns the time at which tuning ended, or -1 after 'limit' seconds.
    auto stuck = [](AutoTunePID& pid, float input, double limit) {
        for (int i = 1; i <= static_cast<int>(limit * 10.0); ++i) {
            g_simMillis += 100U;
            pid.update(input, 0.1f);
            if (pid.getOperationalMode() != OperationalMode::Tune) { return 0.1 * i; }
        }
        return -1.0;
    };
    auto isManual = [](const AutoTunePID& pid) { return pid.getOperationalMode() == OperationalMode::Manual; };
    {
        AutoTunePID pid(0.0f, 255.0f);
        pid.setManualGains(1.0f, 2.0f, 3.0f);
        pid.setManualOutput(80.0f);
        pid.enableOutputFilter(0.1f);
        pid.setOutputSlewRate(1.0f);
        pid.setSetpoint(100.0f);
        pid.setTuningTimeout(60.0f);
        pid.setOperationalMode(OperationalMode::Tune);
        pid.update(20.0f, 0.1f);
        near("relay on before the timeout", pid.getOutput(), 255.0, 0.0);
        near("aborts at 60 s", stuck(pid, 20.0f, 120.0), 60.0, 0.11);
        near("output off at once despite filter and slew limit", pid.getOutput(), 0.0, 0.0);
        near("mode is Manual", isManual(pid), 1.0, 0.0);
        near("flag is set", pid.hasTuningTimedOut(), 1.0, 0.0);
        near("Kp kept", pid.getKp(), 1.0, 0.0);
        near("Ki kept", pid.getKi(), 2.0, 0.0);
        near("Kd kept", pid.getKd(), 3.0, 0.0);
        for (int i = 0; i < 100; ++i) { pid.update(20.0f, 0.1f); }
        near("output stays off", pid.getOutput(), 0.0, 0.0);
        pid.setOperationalMode(OperationalMode::Tune);
        near("flag cleared when tuning restarts", pid.hasTuningTimedOut(), 0.0, 0.0);
        near("second run gets the full time", stuck(pid, 20.0f, 120.0), 60.0, 0.11);
    }
    {
        AutoTunePID pid(0.0f, 255.0f);
        pid.setSetpoint(100.0f);
        pid.setTuningTimeout(60.0f);
        pid.setOperationalMode(OperationalMode::Tune);
        near("failed sensor (NaN) also times out", stuck(pid, NAN, 120.0), 60.0, 0.11);
        near("NaN: output off", pid.getOutput(), 0.0, 0.0);
    }
    {
        AutoTunePID pid(-100.0f, 100.0f);
        pid.setSetpoint(100.0f);
        pid.setTuningTimeout(60.0f);
        pid.setOperationalMode(OperationalMode::Tune);
        stuck(pid, 20.0f, 120.0);
        near("range -100..100: off is 0, not full reverse", pid.getOutput(), 0.0, 1e-4);
        pid.update(20.0f, 0.1f);
        near("range -100..100: still 0 in Manual", pid.getOutput(), 0.0, 1e-4);
    }
    {
        AutoTunePID pid(100.0f, 200.0f);
        pid.setSetpoint(100.0f);
        pid.setTuningTimeout(60.0f);
        pid.setOperationalMode(OperationalMode::Tune);
        stuck(pid, 20.0f, 120.0);
        pid.update(20.0f, 0.1f);
        near("range 100..200: nearest limit", pid.getOutput(), 100.0, 0.0);
    }
    {
        const uint32_t saved = g_simMillis;
        g_simMillis = 0xFFFFFFFFU - 30000U;
        AutoTunePID pid(0.0f, 255.0f);
        pid.setSetpoint(100.0f);
        pid.setTuningTimeout(60.0f);
        pid.setOperationalMode(OperationalMode::Tune);
        near("millis() rollover: still 60 s", stuck(pid, 20.0f, 120.0), 60.0, 0.11);
        g_simMillis = saved;
    }
    {
        AutoTunePID pid(0.0f, 255.0f);
        pid.setSetpoint(100.0f);
        pid.setOperationalMode(OperationalMode::Tune);
        near("disabled by default: still tuning after 2 h", stuck(pid, 20.0f, 7200.0), -1.0, 0.0);
    }
    {
        // A run that completes in time is unaffected.
        AutoTunePID with(0.0f, 255.0f), without(0.0f, 255.0f);
        Plant a(1.0, 10.0, 3), b(1.0, 10.0, 3);
        with.setTuningTimeout(1000.0f);
        for (AutoTunePID* pid : { &with, &without }) {
            pid->setSetpoint(127.5f);
            pid->setOperationalMode(OperationalMode::Tune);
        }
        tune(with, a);
        tune(without, b);
        near("completed run: same Kp as without timeout", with.getKp(), without.getKp(), 0.0);
        near("completed run: mode is Normal", with.getOperationalMode() == OperationalMode::Normal, 1.0, 0.0);
        near("completed run: flag not set", with.hasTuningTimedOut(), 0.0, 0.0);
    }
}

void testInvalidInput()
{
    section("[7] NaN/Inf measurements");
    for (float bad : { NAN, INFINITY, -INFINITY }) {
        for (bool filter : { false, true }) {
            AutoTunePID pid(0.0f, 255.0f);
            pid.setManualGains(2.0f, 0.05f, 5.0f);
            pid.setSetpoint(100.0f);
            if (filter) { pid.enableInputFilter(0.5f); }
            Plant plant(1.0, 10.0, 2);
            for (int i = 0; i < 3000; ++i) { tick(pid, plant); }
            const double before = pid.getOutput();
            pid.update(bad, 0.1f);
            near("one bad sample: output held", pid.getOutput(), before, 0.0);
            pid.update(static_cast<float>(plant.y()), 0.1f);
            near("next good sample: control continues", pid.getOutput(), before, 0.1);
            near("still regulates", meanTail(pid, plant), 100.0, 0.5);
        }
    }
    for (bool reverse : { false, true }) {
        AutoTunePID pid(0.0f, 255.0f);
        pid.setManualGains(2.0f, 0.0f, 0.0f);
        pid.setSetpoint(reverse ? 20.0f : 60.0f);
        if (reverse) { pid.setOperationalMode(OperationalMode::Reverse); }
        pid.enableOutputFilter(0.5f);
        pid.setOutputSlewRate(1000.0f);
        for (int i = 0; i < 100; ++i) { pid.update(40.0f, 0.1f); }
        near("before sensor failure", pid.getOutput(), 40.0, 0.01);
        for (int i = 0; i < 8; ++i) { pid.update(NAN, 0.1f); }
        near("0.8 s without sensor: held", pid.getOutput(), 40.0, 0.01);
        for (int i = 0; i < 3; ++i) { pid.update(NAN, 0.1f); }
        near("1.1 s without sensor: off at once", pid.getOutput(), 0.0, 0.0);
        for (int i = 0; i < 1000; ++i) { pid.update(NAN, 0.1f); }
        near("stays off", pid.getOutput(), 0.0, 0.0);
        pid.update(40.0f, 0.1f);
        near("sensor back: output filter restarts from off", pid.getOutput(), 20.0, 0.01);
        for (int i = 0; i < 100; ++i) { pid.update(40.0f, 0.1f); }
        near("recovers by itself", pid.getOutput(), 40.0, 0.01);
        for (int i = 0; i < 8; ++i) { pid.update(NAN, 0.1f); }
        near("next dropout gets a full hold time again", pid.getOutput(), 40.0, 0.01);
    }
    {
        // Input rises steadily at 10/s; the D term must not see the gap as a jump.
        AutoTunePID pid(-1000.0f, 1000.0f);
        pid.setManualGains(0.0f, 0.0f, 2.0f);
        pid.update(0.0f, 0.1f);
        pid.update(1.0f, 0.1f);
        for (int i = 0; i < 4; ++i) { pid.update(NAN, 0.1f); }
        pid.update(6.0f, 0.1f);
        near("D term after a 4-sample gap", pid.getOutput(), -20.0, 0.01);
        pid.update(7.0f, 0.1f);
        near("D term one sample later", pid.getOutput(), -20.0, 0.01);
    }
    {
        // Very first measurement invalid (sensor still starting), standard update().
        AutoTunePID pid(-1000.0f, 1000.0f);
        pid.setManualGains(1.0f, 0.0f, 2.0f);
        pid.setSetpoint(100.0f);
        pid.update(NAN);
        g_simMillis += 100U;
        pid.update(80.0f);
        near("first measurement NaN: no NaN, no D kick", pid.getOutput(), 20.0, 0.01);
    }
    {
        AutoTunePID pid(-100.0f, 100.0f);
        pid.setManualGains(1.0f, 0.0f, 0.0f);
        pid.setSetpoint(50.0f);
        pid.update(0.0f, 0.1f);
        pid.update(NAN, 5.0f);
        near("range -100..100, 5 s gap: off is 0", pid.getOutput(), 0.0, 0.0);
    }
    {
        AutoTunePID pid(0.0f, 100.0f);
        pid.setManualOutput(75.0f);
        pid.setOperationalMode(OperationalMode::Manual);
        for (int i = 0; i < 50; ++i) { pid.update(NAN, 0.1f); }
        near("Manual mode does not depend on the sensor", pid.getOutput(), 75.0, 0.0);
    }
    {
        AutoTunePID pid(0.0f, 100.0f);
        pid.setManualGains(1.0f, 1.0f, 0.0f);
        pid.setSetpoint(50.0f);
        pid.update(40.0f, NAN);
        pid.update(40.0f, 0.1f);
        near("NaN dt does not corrupt the integral", pid.getOutput(), 11.0, 0.02);
    }
}

} // namespace

int main()
{
    testUltimateGain();
    testReverseDerivative();
    testCoolingTune();
    testInputFilterRange();
    testAntiWindup();
    testTuningTimeout();
    testInvalidInput();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
