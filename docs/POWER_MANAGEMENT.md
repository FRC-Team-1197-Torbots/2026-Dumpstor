# Portable 2027 Power Management & Diagnostics System

The [`frc.robot.power`](../src/main/java/frc/robot/power) package and [`tools/power_log_analyzer.py`](../tools/power_log_analyzer.py) are self-contained and depend **only** on WPILib 2027 (`2027.0.0-alpha-7`) and Phoenix 6 (`26.70.0-alpha-2`). Zero robot-specific constants or subsystems are imported inside `frc.robot.power`.

## Porting to Next Year's 2027 Robot

1. Copy the entire directory `src/main/java/frc/robot/power/` into your new 2027 robot project.
2. Copy `tools/power_log_analyzer.py` into your new repository.
3. In `Robot.java`:
   - Call `DataLogManager.start()` and `SignalLogger.start()` in `Robot()`.
   - Call `m_robotContainer.getPowerManager().periodic()` in `robotPeriodic()`.
4. In `RobotContainer.java`:
   - Instantiate `PowerManager powerManager = new PowerManager(PowerPolicyConfig.defaults());` (customize `monitoredCanPorts`, `brownoutVoltageV`, or budgets if needed).
   - Register every subsystem's motors with `powerManager.registerTalonFX(...)` and priority (`CRITICAL`, `HIGH`, `MEDIUM`, `LOW`).
   - Optionally call `powerManager.registerPairedMotors(...)` on dual-motor mechanisms and `powerManager.registerLoadShedListener(...)` to pause non-critical idle behaviors (e.g., idle flywheel spin-up or heaters) when `LoadShedTier` escalates.

## Logged Telemetry Paths

- **High-rate Direct DataLog (`.wpilog`, 50 Hz):**
  - `Power/System/*` (BatteryVoltage_V, InputVoltage_V, Rail3V3Voltage_V, Rail3V3Current_A, Rail3V3Enabled, Rail3V3Faults, CPUTemp_C, IsBrownedOut, IsSysActive, BrownoutCount, EstimatedTotalCurrent_A, EstimatedTotalPower_W, TotalEnergy_Wh)
  - `Power/Battery/*` (`OpenCircuitVoltage_V`, `InternalResistance_Ohms`, `VoltageSag_V`, `MaxSafeCurrent_A`, `PredictedVoltageAt100A_V`, `Confidence`, `HealthStatus`)
  - `Power/AI/*` (`BrownoutRiskScore`, `TimeToBrownout_s`, `VoltageSlope_Vps`, `LoadShedTier`, `RecommendedShedTier`, `TopSubsystem`, `TopSubsystemCurrent_A`, `TopSubsystemSharePct`, `TopMotor`, `TopMotorCurrent_A`, `StallDetected`, `StalledMotors`, `DifferentialFightDetected`)
  - `Power/CAN/<CAN_S0|CAN_S1|CAN_S4>/*` (`UtilizationPct`, `BusOffCount`, `TxFullCount`, `ReceiveErrorCount`, `TransmitErrorCount`)
  - `Power/Subsystems/<Subsystem>/*` (`SupplyCurrent_A`, `StatorCurrent_A`, `Power_W`, `Energy_Wh`, `PeakSupplyCurrent_A`)
  - `Power/Motors/<Subsystem>/<Motor>/*` (`SupplyCurrent_A`, `StatorCurrent_A`, `AppliedVoltage_V`, `SupplyVoltage_V`, `Velocity_RPS`, `Position_Rots`, `Temp_C`, `CurrentScale`, `IsStalled`)
- **Live Dashboard (`NetworkTables /Telemetry/Power/...`)** & **CTRE `.hoot` (`SignalLogger`):** System, Battery, AI, CAN, and Subsystem summaries are mirrored automatically.

## Offline Post-Match Analysis

Run the zero-dependency Python analyzer after any match or practice session:

```bash
python tools/power_log_analyzer.py path/to/WPILIB_match.wpilog --json-out match_report.json
```

Generate and inspect a synthetic test log anytime:

```bash
python tools/power_log_analyzer.py --generate-demo-wpilog /tmp/demo.wpilog --json-out /tmp/demo.json
```
