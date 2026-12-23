# Using the AutoTunePID Library

The `AutoTunePID` library is a powerful tool for adaptive PID control in Arduino projects. It features automatic tuning based on methods like **Ziegler-Nichols**, **Cohen-Coon**, **IMC**, **Tyreus-Luyben**, and **Lambda Tuning (CLD)**, as well as manual tuning options. This guide provides a detailed explanation of how to integrate and use the library effectively.

---

## Table of Contents

1. [Initialization](#initialization)
2. [Setting the Setpoint](#setting-the-setpoint)
3. [Selecting the Tuning Method](#selecting-the-tuning-method)
4. [Manual Tuning](#manual-tuning)
5. [Input and Output Filtering](#input-and-output-filtering)
6. [Anti-Windup](#anti-windup)
7. [Updating the Controller](#updating-the-controller)
8. [Retrieving PID Gains and Output](#retrieving-pid-gains-and-output)
9. [Auto-Tuning Behavior](#auto-tuning-behavior)
10. [Operational Modes](#operational-modes)
11. [Oscillation Modes](#oscillation-modes)
12. [Example Sketches](#example-sketches)
13. [Summary of Methods](#summary-of-methods)

---

## Initialization

To initialize the `AutoTunePID` controller, you need to specify the **minimum and maximum output values** for the PID controller. Additionally, you can define the **tuning method**, which defaults to `ZieglerNichols`.

### Example

```cpp
#include <AutoTunePID.h>

using namespace atp;

// Create an instance of AutoTunePID with a specified output range
AutoTunePID pidController(0.0f, 255.0f, TuningMethod::ZieglerNichols);

// For high-precision bidirectional position control (-255 to 255 range)
AutoTunePID robotJointPID(-255.0f, 255.0f, TuningMethod::CohenCoon);
```

In this example, the `pidController` is configured to output values between **0.0 and 255.0** using the **Ziegler-Nichols** tuning method.

---

## Setting the Setpoint

The **setpoint** represents the target value that the system aims to achieve. Use `setSetpoint()` to define it.

### Example

```cpp
pidController.setSetpoint(100.0f); // Set the target value to 100.0
```

This sets the desired system state to a value of **100.0**.

---

## Selecting the Tuning Method

The **tuning method** determines how the PID gains are calculated. Use `setTuningMethod()` to choose one of the following options:

- `TuningMethod::ZieglerNichols`: A popular method for process control.
- `TuningMethod::CohenCoon`: Useful for processes with significant time delays.
- `TuningMethod::IMC`: Balances robustness and response speed.
- `TuningMethod::TyreusLuyben`: Minimizes overshoot and improves stability.
- `TuningMethod::LambdaTuning`: Uses the Lambda Tuning (CLD) method for systems with dead time.
- `TuningMethod::Manual`: For direct user-defined gains.

### Example

```cpp
pidController.setTuningMethod(TuningMethod::LambdaTuning);
```

This sets the tuning method to **Lambda Tuning (CLD)** for systems with significant dead time.

---

## Manual Tuning

If you prefer **manual tuning**, set the PID gains directly using `setManualGains()`.

### Example

```cpp
pidController.setManualGains(1.0f, 0.5f, 0.1f); // Set Kp, Ki, and Kd
```

This allows precise control over the **proportional**, **integral**, and **derivative gains**.

---

## Input and Output Filtering

**Input and output filtering** smoothens noisy signals, enhancing the controller's performance. Enable filtering and define a smoothing factor (`alpha`) between **0.01 and 1.0**. Smaller values result in more smoothing.

- `enableInputFilter(alpha)`: Smooths the input signal.
- `enableOutputFilter(alpha)`: Smooths the output signal.

### Example

```cpp
pidController.enableInputFilter(0.2f); // Apply input smoothing with alpha = 0.2
pidController.enableOutputFilter(0.3f); // Apply output smoothing with alpha = 0.3
```

These functions improve stability in systems prone to noise.

---

## Anti-Windup

**Anti-windup** prevents the integral term from accumulating excessively when the output is saturated. Use `enableAntiWindup()` to enable or disable this feature and set a threshold.

### Example

```cpp
pidController.enableAntiWindup(true, 0.8f); // Enable anti-windup with 80% threshold
```

The threshold is a fraction of the output span and applies to the integral contribution (`Ki * integral`, in output units). While the output is saturated, integration stops once the contribution exceeds the threshold. An unsaturated controller can always integrate up to the full output range, so the threshold does not cause a steady-state offset.

---

## Updating the Controller

The `update()` function processes the **current input** and calculates the appropriate **output**. Call it within the control loop.

### Example

```cpp
void loop() {
    float sensorValue = static_cast<float>(analogRead(A0)); // Read sensor input
    pidController.update(sensorValue);

    float output = pidController.getOutput();
    analogWrite(3, static_cast<int>(output)); // Send output to the actuator
}
```

This example continuously updates the PID output based on the sensor reading.

---

## Retrieving PID Gains and Output

Retrieve the computed or manually set PID gains, output, and configuration values:

- `getKp()`, `getKi()`, `getKd()`: Access the proportional, integral, and derivative gains.
- `getOutput()`: Access the controller's current output.
- `getKu()`: Retrieve the ultimate gain (Ku) from auto-tuning.
- `getTu()`: Retrieve the oscillation period (Tu) from auto-tuning.
- `getSetpoint()`: Retrieve the current setpoint value.
- `getOperationalMode()`: Retrieve the current operational mode.
- `getLambda()`: Retrieve the lambda parameter value.

### Example

```cpp
float kp = pidController.getKp();
float ki = pidController.getKi();
float kd = pidController.getKd();

Serial.print("Kp: "); Serial.println(kp);
Serial.print("Ki: "); Serial.println(ki);
Serial.print("Kd: "); Serial.println(kd);
```

This prints the current PID parameters to the Serial Monitor.

---

## Invalid Measurements

In **Normal**, **Reverse** and **Auto** modes, `NaN` and infinite measurements are ignored so that they cannot corrupt the controller:

- Up to 1 second: the last output is held.
- From 1 second: the output is switched off (zero, or the limit nearest to zero if the range does not include it).
- The next valid measurement resumes control with the integral term kept.

Make sure that "output off" is a safe state for your process, and raise an alarm in your own code if a sensor fails permanently. A sensor that fails with a plausible number (for example 0 or full scale) cannot be detected this way. In **Tune** mode, use `setTuningTimeout()`.

---

## Auto-Tuning Behavior

When **auto-tuning** is enabled, the library uses one of the supported methods (e.g., Ziegler-Nichols, Cohen-Coon, IMC, Tyreus-Luyben, or Lambda Tuning) to compute optimal gains. These gains are applied automatically after tuning completes.

### Notes

- Ensure the system can oscillate safely during the tuning process.
- Adjust tuning duration and output limits to match your system's dynamics.

### Tuning Timeout

If the process never oscillates (disconnected or failed sensor, wrong control direction, unreachable setpoint), the relay output stays on. Set a timeout to stop this. It is disabled by default because a suitable value depends on the process:

```cpp
pid.setTuningTimeout(600.0f); // Abort after 10 minutes
pid.setOperationalMode(OperationalMode::Tune);

// In the control loop, after pid.update(currentInput):
if (pid.hasTuningTimedOut()) {
    // Output is off, mode is Manual, previous gains are kept
}
```

On timeout the output becomes zero (or the limit nearest to zero if the range does not include it), the mode changes to **Manual** at that output, replacing any value set with `setManualOutput()`, and the previous gains are kept. The controller stays there until you select another mode; for cooling systems select **Reverse**, not **Normal**. The flag is cleared when `Tune` is selected again.

The timeout is checked inside `update()`, so it does not replace independent over-temperature protection.

---

## Operational Modes

The library supports **multiple operational modes** to adapt the PID controller's behavior based on the system's needs. Use `setOperationalMode()` to select one of the following modes:

- **Normal**: Standard PID operation (error = setpoint - input).
- **Reverse**: Reverses the error calculation for cooling systems (error = input - setpoint).
- **Manual**: Direct output control (0-100%), bypasses PID calculations entirely.
- **Override**: Emergency override with fixed output value for safety conditions.
- **Track**: Output follows a reference signal, useful for startup/shutdown sequences.
- **Hold**: Stops all calculations and maintains current output to save resources.
- **Preserve**: Minimal calculations with error monitoring, maintains system responsiveness.
- **Tune**: Performs auto-tuning to determine `Tu` and `Ku`.
- **Auto**: Automatically selects the best operational mode based on system behavior.

### Reverse Mode for Cooling Systems

The **Reverse mode** is specifically designed for cooling applications where you want to activate cooling when the measured value exceeds the setpoint:

```cpp
using namespace atp;

// For cooling systems (e.g., Peltier cells, refrigeration)
pid.setOperationalMode(OperationalMode::Reverse);
```

**Behavior:**
- When `input > setpoint`: Error is **positive** → Cooling activated (positive output)
- When `input < setpoint`: Error is **negative** → Cooling deactivated
- When `input = setpoint`: Error is **zero** → Cooling deactivated

To auto-tune a cooling system, select `Reverse` first and then `Tune`. The relay then drives the process in the cooling direction and the controller returns to `Reverse` when tuning completes:

```cpp
pid.setOperationalMode(OperationalMode::Reverse);
pid.setOperationalMode(OperationalMode::Tune);
```

**Example:** Temperature control at 12°C
- Temp = 15.0°C: Error = 15-12 = +3 → **COOLING ON**
- Temp = 10.0°C: Error = 10-12 = -2 → **COOLING OFF**
- Temp = 12.0°C: Error = 0 → **COOLING OFF**

### Manual Mode for Direct Control

The **Manual mode** allows direct control of the output without PID calculations:

```cpp
using namespace atp;

// Switch to manual control
pid.setOperationalMode(OperationalMode::Manual);
pid.setManualOutput(75.0f); // Set output to 75%

// In the control loop:
pid.update(currentInput); // This will output 75% regardless of input
```

**Use cases:**
- Testing actuator response
- Emergency manual override
- Calibration procedures
- Maintenance operations

### Override Mode for Safety

The **Override mode** provides emergency override with a fixed output value:

```cpp
using namespace atp;

// Emergency shutdown - set output to minimum
pid.setOperationalMode(OperationalMode::Override);
pid.setOverrideOutput(0.0f); // Force output to 0

// Safety valve activation - set output to maximum
pid.setOperationalMode(OperationalMode::Override);
pid.setOverrideOutput(100.0f); // Force output to maximum
```

**Use cases:**
- Emergency shutdown procedures
- Safety interlock activation
- System protection protocols

### Track Mode for Startup/Shutdown

The **Track mode** makes the output follow a reference signal:

```cpp
using namespace atp;

// Startup sequence - gradually increase output
pid.setOperationalMode(OperationalMode::Track);
for(float ref = 0.0f; ref <= 100.0f; ref += 10.0f) {
    pid.setTrackReference(ref);
    pid.update(currentInput); // Output follows reference
    delay(1000);
}

// Shutdown sequence - gradually decrease output
for(float ref = 100.0f; ref >= 0.0f; ref -= 10.0f) {
    pid.setTrackReference(ref);
    pid.update(currentInput); // Output follows reference
    delay(1000);
}
```

**Use cases:**
- Controlled startup/shutdown sequences
- Bumpless transfer between control modes
- System commissioning procedures

### Example

```cpp
using namespace atp;

pidController.setOperationalMode(OperationalMode::Tune); // Set mode to Tune for auto-tuning
```

This sets the operational mode to **Tune**, enabling auto-tuning.

---

## Oscillation Modes

The library supports **three oscillation modes** for auto-tuning, which determine the amplitude of the oscillations during the tuning process:

- **Normal**: Full oscillation (`MaxOutput - MinOutput`).
- **Half**: Half oscillation (`1/2 MaxOutput - 1/2 MinOutput`).
- **Mild**: Mild oscillation (`1/4 MaxOutput - 1/4 MinOutput`).

You can also set the **number of oscillation steps** for auto-tuning. The default steps for each mode are:

- **Normal**: 10 steps.
- **Half**: 20 steps.
- **Mild**: 40 steps.

### Example

```cpp
using namespace atp;

pidController.setOscillationMode(OscillationMode::Half); // Set oscillation mode to Half
pidController.setOscillationSteps(15); // Set custom oscillation steps (default is 20 for Half mode)
```

This sets the oscillation mode to **Half** and overrides the default steps to **15**.

---

## Lambda Parameter Configuration

For **IMC** and **Lambda Tuning** methods, you can configure the **lambda parameter** that controls the trade-off between response speed and robustness. Use `setLambda()` to set this parameter.

### Example

```cpp
using namespace atp;

pidController.setTuningMethod(TuningMethod::LambdaTuning);
pidController.setLambda(0.5f); // Set lambda parameter for Lambda Tuning
```

This sets the lambda parameter to **0.5**, which provides a balanced trade-off between speed and robustness.

---

## Advanced Usage: Deterministic Timing

By default, the `update(input)` method uses the built-in Arduino `millis()` function to determine the time elapsed (`dt`) since the last call. While convenient, the main `loop()` can suffer from jitter if other tasks (like `Serial.print()` or delays) block execution.

For high-performance or strict real-time environments, you can use the overloaded **Explicit Delta-Time API**, `update(input, dt)`. This bypasses `millis()` completely.

### Standard vs. Deterministic

**Standard Execution (Prone to Jitter):**
```cpp
void loop() {
    float input = readSensor();
    pid.update(input); // Uses millis() internally
    
    doHeavyTask(); // Causes variable delay, affecting PID accuracy
}
```

**Deterministic Execution (Jitter-Free):**
```cpp
// ISR that fires exactly every 50ms (0.05 seconds)
ISR(TIMER1_COMPA_vect) {
    float input = readSensor();
    pid.update(input, 0.05f); // Explicit dt passed in seconds
}
```

This ensures the math core of the PID controller operates with perfect timing, which is crucial for systems that require high precision and stability.

---

## Advanced Control Patterns

The `AutoTunePID` library's modular design allows for advanced control strategies beyond single-loop PID.

### Cascade Control

Cascade control uses two PID controllers where the **Master** loop's output becomes the **Slave** loop's setpoint. This is highly effective for processes with significant dead time or those subject to frequent supply-side disturbances (e.g., pressure fluctuations in a flow control system).

```cpp
// Master loop (Pressure) -> Slave loop (Flow)
pressureMaster.update(currentPressure);
flowSlave.setSetpoint(pressureMaster.getOutput());
flowSlave.update(currentFlow);
```

### CC/CV Charging

By combining state machines with multiple PID instances, you can implement **Constant Current / Constant Voltage** charging profiles. Use `setOperationalMode(OperationalMode::Override)` to safely transition between loops or shut down the system.

---

## Example Sketches

### 1. Ziegler-Nichols Example: Temperature Control

```cpp
#include <AutoTunePID.h>

using namespace atp;

AutoTunePID tempController(0.0f, 255.0f, TuningMethod::ZieglerNichols);

void setup() {
    tempController.setSetpoint(75.0f); // Target temperature
    tempController.enableInputFilter(0.1f); // Enable input filtering
    tempController.enableAntiWindup(true, 0.8f); // Enable anti-windup
    tempController.setOscillationMode(OscillationMode::Normal); // Set oscillation mode to Normal
    tempController.setOperationalMode(OperationalMode::Tune); // Set operational mode to Tune
}

void loop() {
    float temp = readTemperature(); // Read temperature sensor
    tempController.update(temp); // Update PID controller
    analogWrite(HEATER_PIN, static_cast<int>(tempController.getOutput())); // Control heater
    delay(100);
}
```

### 2. Cohen-Coon Example: Motor Speed Control

```cpp
#include <AutoTunePID.h>

using namespace atp;

AutoTunePID motorController(0.0f, 255.0f, TuningMethod::CohenCoon);

void setup() {
    motorController.setSetpoint(1500.0f); // Target RPM
    motorController.enableInputFilter(0.2f); // Enable input filtering
    motorController.enableAntiWindup(true, 0.7f); // Enable anti-windup
    motorController.setOscillationMode(OscillationMode::Half); // Set oscillation mode to Half
    motorController.setOperationalMode(OperationalMode::Tune); // Set operational mode to Tune
}

void loop() {
    float rpm = readEncoderSpeed(); // Read motor speed
    motorController.update(rpm); // Update PID controller
    analogWrite(MOTOR_PIN, static_cast<int>(motorController.getOutput())); // Control motor
    delay(100);
}
```

### 3. IMC Example: Pressure Control

```cpp
#include <AutoTunePID.h>

using namespace atp;

AutoTunePID pressureController(0.0f, 255.0f, TuningMethod::IMC);

void setup() {
    pressureController.setSetpoint(100.0f); // Target pressure
    pressureController.enableInputFilter(0.1f); // Enable input filtering
    pressureController.enableAntiWindup(true, 0.8f); // Enable anti-windup
    pressureController.setLambda(0.5f); // Set lambda parameter for robustness
    pressureController.setOscillationMode(OscillationMode::Normal); // Set oscillation mode to Normal
    pressureController.setOperationalMode(OperationalMode::Tune); // Set operational mode to Tune
}

void loop() {
    float pressure = readPressureSensor(); // Read pressure sensor
    pressureController.update(pressure); // Update PID controller
    analogWrite(PUMP_PIN, static_cast<int>(pressureController.getOutput())); // Control pump
    delay(100);
}
```

### 4. Tyreus-Luyben Example: Chemical Reactor Temperature Control

```cpp
#include <AutoTunePID.h>

using namespace atp;

AutoTunePID reactorController(0.0f, 255.0f, TuningMethod::TyreusLuyben);

void setup() {
    reactorController.setSetpoint(80.0f); // Target reactor temperature
    reactorController.enableInputFilter(0.1f); // Enable input filtering
    reactorController.enableAntiWindup(true, 0.8f); // Enable anti-windup
    reactorController.setOscillationMode(OscillationMode::Half); // Set oscillation mode to Half
    reactorController.setOperationalMode(OperationalMode::Tune); // Set operational mode to Tune
}

void loop() {
    float temp = readReactorTemperature(); // Read reactor temperature
    reactorController.update(temp); // Update PID controller
    analogWrite(HEATER_PIN, static_cast<int>(reactorController.getOutput())); // Control heater
    delay(100);
}
```

### 5. Lambda Tuning Example: Flow Control

```cpp
#include <AutoTunePID.h>

using namespace atp;

AutoTunePID flowController(0.0f, 255.0f, TuningMethod::LambdaTuning);

void setup() {
    flowController.setSetpoint(50.0f); // Target flow rate
    flowController.enableInputFilter(0.15f); // Enable input filtering
    flowController.enableAntiWindup(true, 0.9f); // Enable anti-windup
    flowController.setLambda(0.7f); // Set lambda parameter for flow control
    flowController.setOscillationMode(OscillationMode::Mild); // Set oscillation mode to Mild
    flowController.setOperationalMode(OperationalMode::Tune); // Set operational mode to Tune
}

void loop() {
    float flowRate = readFlowSensor(); // Read flow sensor
    flowController.update(flowRate); // Update PID controller
    analogWrite(VALVE_PIN, static_cast<int>(flowController.getOutput())); // Control valve
    delay(100);
}
```

---

## Summary of Methods

| Method                                | Description                                           |
| ------------------------------------- | ----------------------------------------------------- |
| `setSetpoint(float setpoint)`         | Sets the target value for the PID controller.         |
| `setTuningMethod(TuningMethod)`       | Selects the tuning method.                            |
| `setManualGains(float kp, ki, kd)`    | Sets PID gains manually.                              |
| `enableInputFilter(float alpha)`      | Enables input filtering with a smoothing factor.      |
| `enableOutputFilter(float alpha)`     | Enables output filtering with a smoothing factor.     |
| `enableAntiWindup(bool, float)`       | Enables anti-windup with an optional threshold.       |
| `update(float currentInput)`          | Updates the PID controller with the current input.    |
| `getOutput()`                         | Retrieves the computed PID output.                    |
| `getKp()`, `getKi()`, `getKd()`       | Retrieves the PID gains.                              |
| `getKu()`, `getTu()`                  | Retrieves the ultimate gain and oscillation period.   |
| `getSetpoint()`                       | Retrieves the current setpoint value.                 |
| `getOperationalMode()`                | Retrieves the current operational mode.               |
| `getLambda()`                         | Retrieves the lambda parameter value.                 |
| `setOperationalMode(OperationalMode)` | Sets the operational mode.                            |
| `setOscillationMode(OscillationMode)` | Sets the oscillation mode for auto-tuning.            |
| `setOscillationSteps(int steps)`      | Sets the number of oscillation steps for auto-tuning. |
| `setLambda(float lambda)`             | Sets the lambda parameter for IMC and Lambda Tuning.  |
| `setTuningTimeout(float seconds)`     | Aborts auto-tuning after this time (0 = disabled).    |
| `hasTuningTimedOut()`                 | True if the last tuning run was aborted by timeout.   |

---
