/*
 * ============================================================================
 * K2-OpenKlipper Systems Architecture Model (OMG SysML v2 Textual Notation)
 * ============================================================================
 *
 * Single Source of Truth (SSOT) for steering accuracy, precision, real-time
 * performance, safety, and future roadmap engineering across the Creality K2
 * series (K2 Plus F008, K2 F021, K2 Pro F012) running K2-OpenKlipper.
 *
 * Baseline Repository Audit:
 *   - 21-crate pure-Rust workspace (~254 kLOC) + mainline Linux 6.18.64-k2plus
 *   - 8 active compute nodes: Allwinner T113-i (Dual Cortex-A7), GD32F303RET6
 *     (mcu), GD32F303CBT6 (nozzle_mcu), 5x CH32V303CBT6 FOC servos (X/Y/Z/Z1/E)
 *   - Auxiliary bus peripherals: 2x CH32V003 belt tensioners (0x21/0x22),
 *     4-slot CFS (0x01..0x04), side-spool RFID (GD32E230)
 *   - 4 onboard physical sensing modalities: 15-bit MT6826S shaft encoders +
 *     shunt currents/LESO, 1280 Hz CS1237 nozzle load cell, 1600 Hz LIS2DW
 *     toolhead IMU, and 20.6 um/px coaxial-LED down-facing nozzle microscope.
 *
 * Standard Library Dependencies:
 *   Uses OMG SysML v2 standard ScalarValues and VerificationCases libraries.
 *   All engineering units are encoded explicitly in attribute names (_um, _mm,
 *   _degC, _Hz, _kHz, _MHz, _s, _ms, _us, _A, _V, _N, _W, _KiB, _MiB, _B, _bps)
 *   so constraint expressions remain self-contained and machine-checkable.
 */

package K2OpenKlipper {
    private import ScalarValues::*;
    private import VerificationCases::VerdictKind;

    doc /*
     * North-Star Mission:
     * Deliver the most accurate (true-to-CAD) and precise (repeatable, low-variance)
     * CoreXY 3D printer operating at optimal mechanical, thermal, rheological,
     * real-time compute, and energy efficiency — on 100% open, auditable Rust
     * firmware from Linux PID 1 down to the 28.571 kHz FOC current loops.
     */

    // =========================================================================
    // 1. DOMAIN TYPES, SIGNALS & ENUMERATIONS
    // =========================================================================
    package DomainTypes {

        enum def PrinterModel {
            enum K2Plus_F008;
            enum K2_F021;
            enum K2Pro_F012;
        }

        enum def FocBoardVariant {
            enum Nema17Axis023;       // 50 mOhm shunt, R=0.78 Ohm, L=1.40 mH, Ke=0.098676, Icont=4.0 A, FWC=5.5 A
            enum ExtruderPancake022;  // 20 mOhm shunt, R=2.00 Ohm, L=1.20 mH, Ke=0.046300, Icont=2.5 A, FWC=off
        }

        enum def McuBoardVariant {
            enum MainboardGD32F303RET6;  // 512 KiB Flash, 64 KiB SRAM, CRC-16/XMODEM (poly 0x1021)
            enum NozzleGD32F303CBT6;     // 128 KiB Flash, 32 KiB SRAM, CRC-16/BUYPASS (poly 0x8005)
        }

        enum def CalibrationMaturity {
            enum BaselineVerified;
            enum InProgress;
            enum PlannedRoadmap;
        }

        enum def ExtrusionFaultDiagnosis {
            enum Nominal;
            enum UpstreamDragOrTangle;     // High iq_E / z3_E, Low/Dropping F_nozzle
            enum DownstreamPartialClog;    // High iq_E / z3_E, High F_nozzle
            enum FilamentStripOrGrind;     // Sudden drop in both + tracking skip
            enum MoisturePopDetected;      // High-freq transient pressure spikes
        }

        item def KlipperSerialFrame {
            attribute maxBytes : Integer = 64;
            attribute receiveWindowBytes : Integer = 384;
            attribute baudRate_bps : Integer = 1250000;        // Auto-falls back to 625k / 230.4k on legacy FW
        }

        item def Rs485BusFrame {
            attribute preambleHex : String = "0xF7";
            attribute maxMotorTxBytes : Integer = 96;          // Guard against stock 100 B DMA1_Ch3 overflow
            attribute maxTransparentBytes : Integer = 60;      // nozzle_mcu transparent_send ceiling
            attribute maxTraceChunkBytes : Integer = 58;       // 6-sample opcode 0x17 chunk
            attribute crc8PolyHex : String = "0x07";
        }

        item def HardwareStepPulse {
            attribute microsteps : Integer = 16;
            attribute linearResolutionXY_um : Real = 12.5;     // 40 mm / 3200 microsteps
            attribute encoderResolutionXY_um : Real = 1.2207;  // 40 mm / 32768 counts (15-bit)
        }

        item def HardwareContactEdge;
        item def HardwareStallAlert;
        item def ArcSwapTelemetrySnapshot;
        item def BinaryUiIpcPacket;
        item def H264NalStream;
        item def MjpegMicroscopeFrame {
            attribute width_px : Integer = 1600;
            attribute height_px : Integer = 1200;
            attribute resolution_um_per_px : Real = 20.6;
        }
        item def PowerRail24V {
            attribute nominal_V : Real = 24.5;
            attribute minSafe_V : Real = 20.5;
        }
        item def PowerRail5V;
        item def HeaterAcPower;
        item def ThermalEnergyFlow;
        item def MechanicalForceN;
    }

    // =========================================================================
    // 2. INTERFACE & PORT DEFINITIONS (ICD CONTRACTS)
    // =========================================================================
    package Interfaces {
        private import DomainTypes::*;

        port def KlipperUartPort {
            out item txFrame : KlipperSerialFrame;
            in item rxFrame : KlipperSerialFrame;
        }

        port def Rs485HalfDuplexPort {
            inout item frame : Rs485BusFrame;
        }

        port def StepDirHardwarePort {
            out item stepDir : HardwareStepPulse;
            in item stallOrFault : HardwareStallAlert;
        }

        port def PrTouchContactPort {
            out item contactLow : HardwareContactEdge; // nozzle_mcu:PA15 -> mcu:PC7
        }

        port def ArcSwapTelemetryPort {
            out item snapshot : ArcSwapTelemetrySnapshot;
        }

        port def BinaryUiIpcPort {
            inout item packet : BinaryUiIpcPacket; // /run/k2raker-ui.sock
        }

        port def UvcH264Port {
            in item video : H264NalStream;
        }

        port def NozzleMicroscopePort {
            out item powerGatePf2 : PowerRail5V; // GPIO 162 active-LOW, RAII guarded
            in item frame : MjpegMicroscopeFrame;
        }

        port def Switched24VKillPort {
            out item rail24V : PowerRail24V; // PE12 / GPIO 140 active-LOW (<1 ms kill)
        }

        interface def KlipperUartLink {
            end host : KlipperUartPort;
            end mcu : ~KlipperUartPort;
        }

        interface def Rs485BusLink {
            end arbiter : Rs485HalfDuplexPort;
            end device : Rs485HalfDuplexPort;
        }

        interface def StepDirLink {
            end stepGen : StepDirHardwarePort;
            end servo : ~StepDirHardwarePort;
        }

        interface def PrTouchHardwareStopLink {
            end loadCellMcu : PrTouchContactPort;
            end mainMcu : ~PrTouchContactPort;
        }

        interface def WaitFreeHostTelemetryLink {
            end rtMotionCore : ArcSwapTelemetryPort;
            end controlPlaneCore : ~ArcSwapTelemetryPort;
        }
    }

    // =========================================================================
    // 3. PARAMETRIC PHYSICS & ERROR BUDGET CONSTRAINTS
    // =========================================================================
    package ParametricErrorBudgets {

        /*
         * 3.1 Total 3D XY Dimensional Accuracy (Trueness) Error Budget (RSS)
         *
         * Decomposes printed part XY error across a 350x350 mm build plate into
         * orthogonal physical contributors. Squared inequality form ensures
         * exact verification without external math libraries.
         */
        constraint def XyDimensionalAccuracyBudget {
            doc /*
             * RSS combination of all XY dimensional error contributors on a 100 mm
             * reference engineering feature (target <= 35 um; current uncompensated
             * baseline ~120-250 um dominated by skew, shrinkage, and bore pull-in).
             */
            in eFrameSkew_um : Real;          // Target <= 10.0 um (via NOZZLE_CAM_METROLOGY_CAL)
            in eMaterialShrink_um : Real;     // Target <= 15.0 um (per-slot isotropic/anisotropic scale)
            in eServoTracking_um : Real;      // Measured 2.36-2.70 um RMS (matched Kp=250..300)
            in eSpatialRinging_um : Real;     // Target <= 10.0 um (via 2D spatial MZV + cross-axis cancel)
            in eChordBlendDev_um : Real;      // Target <= 15.0 um outer wall G2 spline tolerance
            in eExtrusionWidth_um : Real;     // Target <= 15.0 um (Synced PA + 2-state VE + optical flow)
            in eThermalFrameDrift_um : Real;  // Target <= 12.0 um (chamber-temp gantry expansion model)
            in budgetRss_um : Real;

            (eFrameSkew_um * eFrameSkew_um +
             eMaterialShrink_um * eMaterialShrink_um +
             eServoTracking_um * eServoTracking_um +
             eSpatialRinging_um * eSpatialRinging_um +
             eChordBlendDev_um * eChordBlendDev_um +
             eExtrusionWidth_um * eExtrusionWidth_um +
             eThermalFrameDrift_um * eThermalFrameDrift_um)
                <= (budgetRss_um * budgetRss_um)
        }

        /*
         * 3.2 Total Z-Axis & First-Layer Height Accuracy Budget (RSS)
         */
        constraint def ZHeightAccuracyBudget {
            doc /*
             * Combines PRTouch load-cell tap repeatability (<1-2.3 um), dual-Z tilt
             * residual, bed mesh interpolation error, hotend thermal elongation error,
             * and bed heat-soak transient warp into a <= 15 um first-layer Z budget.
             */
            in eLoadCellRepeat_um : Real;     // Measured <= 2.3 um std-dev
            in eDualZTiltResidual_um : Real;  // Target <= 5.0 um across build footprint
            in eBedMeshInterp_um : Real;      // Target <= 8.0 um (adaptive bicubic/Lagrange)
            in eHotNozzleGrowth_um : Real;    // Target <= 6.0 um (quad temp comp + optical Z_ADJUST)
            in eBedThermalSoak_um : Real;     // Target <= 8.0 um (gated soak / thermal equilibrium)
            in budgetRss_um : Real;

            (eLoadCellRepeat_um * eLoadCellRepeat_um +
             eDualZTiltResidual_um * eDualZTiltResidual_um +
             eBedMeshInterp_um * eBedMeshInterp_um +
             eHotNozzleGrowth_um * eHotNozzleGrowth_um +
             eBedThermalSoak_um * eBedThermalSoak_um)
                <= (budgetRss_um * budgetRss_um)
        }

        /*
         * 3.3 CoreXY Motor A/B Servo Symmetry Law
         *     delta_Y_parasitic = 0.5 * (H_A - H_B) * X_cmd
         */
        constraint def CoreXyServoSymmetryConstraint {
            doc /*
             * Matched closed-loop RMS tracking error between CoreXY motors A (0x81)
             * and B (0x82) eliminates parasitic orthogonal cross-axis distortion.
             */
            in rmsErrA_um : Real;
            in rmsErrB_um : Real;
            in maxSingleAxisRms_um : Real;
            in maxAsymmetry_um : Real;

            rmsErrA_um <= maxSingleAxisRms_um and
            rmsErrB_um <= maxSingleAxisRms_um and
            (rmsErrA_um - rmsErrB_um) <= maxAsymmetry_um and
            (rmsErrB_um - rmsErrA_um) <= maxAsymmetry_um
        }

        /*
         * 3.4 24 V Two-Phase d-q Voltage-Ellipse & Current-Circle Constraint
         *     Shared between k2foc-core (28.571 kHz) and k2fast (lookahead)
         */
        constraint def TwoPhaseVoltageEllipseConstraint {
            doc /*
             * Exact 2-phase PMSM voltage and current operating envelope:
             *   Vd = R_tot * id - p * wm * L * iq
             *   Vq = R_tot * iq + p * wm * L * id + Ke * wm
             *   Vd^2 + Vq^2 <= (headroom * Vbus)^2
             *   id^2 + iq^2 <= I_max^2
             */
            in rTot_Ohm : Real;
            in l_H : Real;
            in ke_Vs_rad : Real;
            in polePairs : Real;
            in wm_rad_s : Real;
            in id_A : Real;
            in iq_A : Real;
            in vbus_V : Real;
            in headroomRatio : Real;
            in iMax_A : Real;

            attribute we_rad_s : Real = polePairs * wm_rad_s;
            attribute vd_V : Real = rTot_Ohm * id_A - we_rad_s * l_H * iq_A;
            attribute vq_V : Real = rTot_Ohm * iq_A + we_rad_s * l_H * id_A + ke_Vs_rad * wm_rad_s;
            attribute vLim_V : Real = headroomRatio * vbus_V;

            (vd_V * vd_V + vq_V * vq_V <= vLim_V * vLim_V) and
            (id_A * id_A + iq_A * iq_A <= iMax_A * iMax_A)
        }

        /*
         * 3.5 Synced PA & Directional Extrusion Mass Conservation Law
         */
        constraint def FilamentMassConservationConstraint {
            doc /*
             * Directional XY shaper split E_X + E_Y == E and G2 spline arc-length
             * redistribution must conserve exact filament mass to <= 1e-9 mm (0 ULP drift).
             */
            in eX_mm : Real;
            in eY_mm : Real;
            in eTotal_mm : Real;
            in maxDrift_mm : Real;

            ((eX_mm + eY_mm) - eTotal_mm) <= maxDrift_mm and
            (eTotal_mm - (eX_mm + eY_mm)) <= maxDrift_mm
        }

        /*
         * 3.6 Constant-Group-Delay Spatial Input Shaper Monotonicity Law (Project 3)
         */
        constraint def SpatialShaperMonotonicityConstraint {
            doc /*
             * Varying shaper frequencies f(x,y) across the 350x350 mm bed MUST
             * preserve a constant global centroid delay T_ref across all moves
             * to guarantee monotonic step clocks (zero time compression/reversal),
             * and cross-axis cancellation pulses must sum to zero DC gain.
             */
            in localCentroidDelay_s : Real;
            in globalRefDelay_s : Real;
            in maxDelaySkew_s : Real;
            in crossAxisPulseSum : Real;

            (localCentroidDelay_s - globalRefDelay_s) <= maxDelaySkew_s and
            (globalRefDelay_s - localCentroidDelay_s) <= maxDelaySkew_s and
            crossAxisPulseSum == 0.0
        }

        /*
         * 3.7 Affine Optical Metrology Safety Bounds (Project 2)
         */
        constraint def MetrologyTransformSafetyConstraint {
            doc /*
             * Optical CMM skew and shrinkage transforms applied in k2fast must be
             * strictly clamped and bypassed during machine-coordinate operations
             * (homing, KZ_ALIGN, NOZZLE_WIPE, CFS chute/cutter).
             */
            in scaleX : Real;
            in scaleY : Real;
            in xySkew_rad : Real;

            scaleX >= 0.985 and scaleX <= 1.020 and
            scaleY >= 0.985 and scaleY <= 1.020 and
            xySkew_rad >= -0.015 and xySkew_rad <= 0.015
        }

        /*
         * 3.8 Hard Real-Time Compute & Shared Bus Safety Constraints
         */
        constraint def RealTimeComputeAndBusConstraint {
            in cpu1UtilPct : Real;
            in cpu1JsonAllocs : Integer;
            in focIsrExec_us : Real;
            in focPwmPeriod_us : Real;
            in rs485TxBytes : Integer;
            in transparentTxBytes : Integer;
            in mcuInvalidPackets : Integer;

            cpu1UtilPct <= 15.0 and
            cpu1JsonAllocs == 0 and
            focIsrExec_us <= 0.30 * focPwmPeriod_us and
            rs485TxBytes <= 96 and
            transparentTxBytes <= 60 and
            mcuInvalidPackets == 0
        }
    }

    // =========================================================================
    // 4. PHYSICAL HARDWARE ARCHITECTURE (BDD + IBD)
    // =========================================================================
    package PhysicalArchitecture {
        private import DomainTypes::*;
        private import Interfaces::*;

        part def CortexA7Core {
            attribute minFreq_MHz : Real = 288.0;
            attribute maxFreq_MHz : Real = 1200.0;
            attribute supportsNeonVfpv4 : Boolean = true;
        }

        part def AllwinnerT113iHostSoC {
            doc /* Dual-core ARMv7-A Cortex-A7 @ 1.2 GHz, 512 MiB DDR3L, 32 GiB eMMC A/B. */
            attribute ramTotal_MiB : Real = 512.0;
            attribute emmcSlotRootfsMax_MiB : Real = 300.0;
            attribute emmcSlotBootMax_MiB : Real = 16.0;
            attribute opteeGuardAddrHex : String = "0x41900000";

            part cpu0 : CortexA7Core {
                doc /* Control plane, irqaffinity=0, RCU callbacks, k2init, k2raker, k2busd, k2screen, k2cam. */
            }
            part cpu1 : CortexA7Core {
                doc /* Isolated RT motion core, rcu_nocbs=1, mlockall, k2klippy SCHED_FIFO 50/80 + ttyS2/S3 IRQs. */
            }

            port ttyS2_mainMcu : KlipperUartPort;
            port ttyS3_nozzleMcu : KlipperUartPort;
            port ttyS5_rs485Bus : Rs485HalfDuplexPort;
            port usb0_chamberCam : UvcH264Port;
            port usb1_nozzleCam : NozzleMicroscopePort;
            port gpio140_pe12Kill : Switched24VKillPort;
        }

        part def MainboardMcu_GD32F303RET6 {
            doc /* ARM Cortex-M4F @ 120 MHz, 512 KiB Flash (zero-wait Bank 0 <= 96 KiB), 64 KiB SRAM, >=3000 move nodes. */
            attribute variant : McuBoardVariant = McuBoardVariant::MainboardGD32F303RET6;
            attribute sysclk_MHz : Real = 120.0;
            attribute iwdgTimeout_ms : Real = 500.0;
            attribute minMoveNodes : Integer = 3000;

            port hostUart : ~KlipperUartPort;
            port stepX : StepDirHardwarePort;
            port stepY : StepDirHardwarePort;
            port stepZ : StepDirHardwarePort;
            port stepZ1 : StepDirHardwarePort;
            port prtouchStopIn : ~PrTouchContactPort; // !PC7
        }

        part def NozzleMcu_GD32F303CBT6 {
            doc /* ARM Cortex-M4F @ 120 MHz, 128 KiB Flash, 32 KiB SRAM, >=1024 move nodes, CS1237, LIS2DW, USART3 bridge. */
            attribute variant : McuBoardVariant = McuBoardVariant::NozzleGD32F303CBT6;
            attribute sysclk_MHz : Real = 120.0;
            attribute iwdgTimeout_ms : Real = 500.0;
            attribute minMoveNodes : Integer = 1024;
            attribute cs1237Odr_Hz : Real = 1280.0;
            attribute lis2dwOdr_Hz : Real = 1600.0;

            port hostUart : ~KlipperUartPort;
            port stepE : StepDirHardwarePort;
            port extruderRs485 : Rs485HalfDuplexPort; // USART3 PB10/PB11 transparent_send (<=60 B)
            port prtouchStopOut : PrTouchContactPort; // PA15
        }

        part def FocServoBackpack_CH32V303 {
            doc /* WCH CH32V303CBT6 QingKe V4F RV32IMACF @ 144 MHz (6 MHz HSE deep standby / 12 MHz @ 625k), MT6826S 15-bit SPI1 encoder. */
            attribute variant : FocBoardVariant;
            attribute rs485AddrHex : String;
            attribute activeClk_MHz : Real = 144.0;
            attribute standbyClk_MHz : Real = 6.0;
            attribute innerLoop_kHz : Real = 28.571;
            attribute outerLoop_kHz : Real = 7.143;
            attribute shunt_mOhm : Real;
            attribute continuousCurrent_A : Real;
            attribute fieldWeakeningEnabled : Boolean;
            attribute factoryCalReadOnlyAddrHex : String = "0x0802_2C00";
            attribute commsDeadman_s : Real = 45.0;

            port stepDirIn : ~StepDirHardwarePort; // PB4 TIM3 HW counter, PB8 EXTI8, PB5 ~EN (<=35 us ISR), PB3 stall
            port rs485 : Rs485HalfDuplexPort;      // USART3 256 B circular DMA
        }

        part def BeltTensioner_CH32V003 {
            attribute rs485AddrHex : String;
            attribute targetTension_N : Real = 140.0;
            attribute mandatoryBusIdle_ms : Real = 8.0;
            attribute calFlashAddrHex : String = "0x0800_3C00";
            port rs485 : Rs485HalfDuplexPort;
        }

        part def SideRfidReader_GD32E230 {
            attribute rs485AddrHex : String = "0x11";
            attribute rfFrontEndI2cAddrHex : String = "0x28";
            attribute coreClock_MHz : Real = 72.0;
            port rs485 : Rs485HalfDuplexPort;
        }

        part def CfsFilamentUnit {
            attribute rs485AddrHex : String = "0x01";
            attribute slotCount : Integer = 4;
            port rs485 : Rs485HalfDuplexPort;
        }

        part def ChamberCamera_UVC_H264 {
            attribute usbVidPid : String = "1d6c:0103";
            attribute streamSpec : String = "1280x720@15fps H.264";
            attribute idleRelease_s : Real = 10.0;
            port videoOut : ~UvcH264Port;
        }

        part def NozzleMicroscope_UVC_MJPEG {
            attribute usbVidPid : String = "32e6:9221";
            attribute resolution_um_per_px : Real = 20.6;
            attribute focalHeight_mm : Real = 12.0;
            attribute nozzleOffsetX_mm : Real = -0.25;
            attribute nozzleOffsetY_mm : Real = -20.80;
            port camPort : ~NozzleMicroscopePort;
        }

        part def ThermalActuatorPlant {
            attribute hotendMax_degC : Real = 390.0;
            attribute bedMax_degC : Real = 135.0;
            attribute chamberMax_degC : Real = 65.0;
            attribute partFanMax_RPM : Real = 15700.0;
            attribute partFanSpinup_s : Real = 0.95;
        }

        part def CoreXyGantryMechanics {
            attribute buildVolumeX_mm : Real = 350.0;
            attribute buildVolumeY_mm : Real = 350.0;
            attribute buildVolumeZ_mm : Real = 350.0;
            attribute gt2PulleyPitch_mm_per_rev : Real = 40.0;
            attribute leadscrewPitch_mm_per_rev : Real = 8.0;
            attribute dualZIndependentTilt : Boolean = true;
        }

        part def K2PrinterPhysicalAssembly {
            attribute model : PrinterModel = PrinterModel::K2Plus_F008;

            // System-level observable performance metrics (targets bound by requirements)
            attribute xyDimensionalError_um : Real;
            attribute zFirstLayerError_um : Real;
            attribute zHomeRepeatability_um : Real;
            attribute hotendTempRms_degC : Real;
            attribute warmStartZTime_s : Real;
            attribute maxPrintVelocity_mm_s : Real = 800.0;
            attribute maxPrintAccel_mm_s2 : Real = 30000.0;

            part hostSoC : AllwinnerT113iHostSoC;
            part mainMcu : MainboardMcu_GD32F303RET6;
            part nozzleMcu : NozzleMcu_GD32F303CBT6;

            part focX : FocServoBackpack_CH32V303 {
                :>> variant = FocBoardVariant::Nema17Axis023;
                :>> rs485AddrHex = "0x81";
                :>> shunt_mOhm = 50.0;
                :>> continuousCurrent_A = 4.0;
                :>> fieldWeakeningEnabled = true;
            }
            part focY : FocServoBackpack_CH32V303 {
                :>> variant = FocBoardVariant::Nema17Axis023;
                :>> rs485AddrHex = "0x82";
                :>> shunt_mOhm = 50.0;
                :>> continuousCurrent_A = 4.0;
                :>> fieldWeakeningEnabled = true;
            }
            part focZ : FocServoBackpack_CH32V303 {
                :>> variant = FocBoardVariant::Nema17Axis023;
                :>> rs485AddrHex = "0x83";
                :>> shunt_mOhm = 50.0;
                :>> continuousCurrent_A = 4.0;
                :>> fieldWeakeningEnabled = false;
            }
            part focZ1 : FocServoBackpack_CH32V303 {
                :>> variant = FocBoardVariant::Nema17Axis023;
                :>> rs485AddrHex = "0x84";
                :>> shunt_mOhm = 50.0;
                :>> continuousCurrent_A = 4.0;
                :>> fieldWeakeningEnabled = false;
            }
            part focE : FocServoBackpack_CH32V303 {
                :>> variant = FocBoardVariant::ExtruderPancake022;
                :>> rs485AddrHex = "0x81_isolated";
                :>> shunt_mOhm = 20.0;
                :>> continuousCurrent_A = 2.5;
                :>> fieldWeakeningEnabled = false;
            }

            part beltTensionerX : BeltTensioner_CH32V003 { :>> rs485AddrHex = "0x21"; }
            part beltTensionerY : BeltTensioner_CH32V003 { :>> rs485AddrHex = "0x22"; }
            part sideRfidReader : SideRfidReader_GD32E230;
            part cfs : CfsFilamentUnit;
            part chamberCam : ChamberCamera_UVC_H264;
            part nozzleCam : NozzleMicroscope_UVC_MJPEG;
            part thermalPlant : ThermalActuatorPlant;
            part gantry : CoreXyGantryMechanics;

            // Physical Interconnects (Internal Block Diagram bindings)
            interface linkMainMcu : KlipperUartLink connect hostSoC.ttyS2_mainMcu to mainMcu.hostUart;
            interface linkNozzleMcu : KlipperUartLink connect hostSoC.ttyS3_nozzleMcu to nozzleMcu.hostUart;
            interface linkPrtouchStop : PrTouchHardwareStopLink connect nozzleMcu.prtouchStopOut to mainMcu.prtouchStopIn;

            interface linkStepX : StepDirLink connect mainMcu.stepX to focX.stepDirIn;
            interface linkStepY : StepDirLink connect mainMcu.stepY to focY.stepDirIn;
            interface linkStepZ : StepDirLink connect mainMcu.stepZ to focZ.stepDirIn;
            interface linkStepZ1 : StepDirLink connect mainMcu.stepZ1 to focZ1.stepDirIn;
            interface linkStepE : StepDirLink connect nozzleMcu.stepE to focE.stepDirIn;

            interface linkRs485X : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to focX.rs485;
            interface linkRs485Y : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to focY.rs485;
            interface linkRs485Z : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to focZ.rs485;
            interface linkRs485Z1 : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to focZ1.rs485;
            interface linkRs485TensX : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to beltTensionerX.rs485;
            interface linkRs485TensY : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to beltTensionerY.rs485;
            interface linkRs485SideRfid : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to sideRfidReader.rs485;
            interface linkRs485Cfs : Rs485BusLink connect hostSoC.ttyS5_rs485Bus to cfs.rs485;
            interface linkRs485E : Rs485BusLink connect nozzleMcu.extruderRs485 to focE.rs485;
        }
    }

    // =========================================================================
    // 5. LOGICAL & SOFTWARE ARCHITECTURE (21 RUST CRATES + KERNEL + OS)
    // =========================================================================
    package SoftwareArchitecture {
        private import DomainTypes::*;
        private import Interfaces::*;

        part def LinuxKernel618 {
            attribute version : String = "6.18.64-k2plus";
            attribute irqAffinityMask : String = "irqaffinity=0";
            attribute rcuNocbsMask : String = "rcu_nocbs=1";
            attribute preemptEnabled : Boolean = true;
            attribute highmemDisabled : Boolean = true;
            attribute apb1Locked_MHz : Real = 100.0;
            attribute rootfsSize_MiB : Real = 13.25;
        }

        // --- Single-Inode Multi-Call Host Workspace (13 host crates in k2bin) ---
        part def Crate_k2bin { doc /* Fat-LTO ARMv7 NEON musl multi-call binary (10.8 MiB via rust-lld) + k2host unified runner. */ }
        part def Crate_k2init { doc /* Pure-Rust PID 1 supervisor (s6-svscan/s6-svc/s6-svstat/systemctl, 0.00 forks/s). */ }
        part def Crate_k2klippy {
            doc /* Pure-Rust Klipper host: config/Jinja2 AST, virtual_sdcard O(1), heaters/FF, drivers, health monitors. */
            port telemetryOut : ArcSwapTelemetryPort;
            port mcuMain : KlipperUartPort;
            port mcuNozzle : KlipperUartPort;
        }
        part def Crate_k2fast {
            doc /* 4096+ lookahead 7-seg S-curve planner, arc coalescing, CoreXY 24V diamond, Z taper, future G2/affine. */
        }
        part def Crate_k2chelper {
            doc /* #![no_std] kinematics, TrapQ, SyncedVe Carreau+2-state Maxwell PA, stepcompress, SCHED_FIFO 80 serialqueue. */
        }
        part def Crate_k2prtouch {
            doc /* NEON CS1237 delta-zip decoder, IIR/triplet filter, 9-rule contact detector, 1600 Hz LIS2DW unpacker. */
        }
        part def Crate_k2pa {
            doc /* 800 Hz HX711/CS1237 SMART_PRIME_CAL rheology solver (Carreau n, Maxwell VE) + Welch PSD FFT shaper. */
        }
        part def Crate_k2vision {
            doc /* Pure-Rust 20.6 um/px coaxial-LED microscope CV: octagonal opening, flow/PA/audit, future CMM metrology. */
        }
        part def Crate_k2busd {
            doc /* SCHED_FIFO 40 RS485 arbiter on /dev/ttyS5: auto 1.25M <-> 230.4k (712 fps), zero-tcdrain, <=96 B guard, 4-family DFU. */
            port busPort : Rs485HalfDuplexPort;
        }
        part def Crate_k2raker {
            doc /* Pure-Rust Moonraker API 1.4.0 + .gz sendfile Hark Mainsail (:80/:4409/:4408/:7126) + UI IPC. */
            port telemetryIn : ~ArcSwapTelemetryPort;
            port uiIpc : BinaryUiIpcPort;
        }
        part def Crate_k2gcode { doc /* Constant-memory streaming G-code object preprocessor, metadata & thumbnail extractor. */ }
        part def Crate_k2screen {
            doc /* Pure-Rust ARGB8888 /dev/fb0 UI + k2splash + PWM5 dimming + Goodix touch over zero-JSON UI IPC. */
            port uiIpc : ~BinaryUiIpcPort;
        }
        part def Crate_k2cam { doc /* Zero-copy V4L2 mmap H.264 -> WebRTC WHEP daemon (236 KiB RssAnon, 0% idle CPU). */ }

        // --- Bare-Metal Embedded Firmware Workspace (8 #![no_std] crates) ---
        part def Crate_k2beltCore {
            doc /* Shared #![no_std] CH32V003 belt tensioner protocol, bounded 0xF7 parser, 40 Hz CS1237 trimmed-mean filter, stepper math. */
        }
        part def Crate_k2beltFw {
            doc /* RV32EC bare-metal CH32V003 firmware (k2b0_023_002, 5,128 B / <=7,168 B protecting 0x0800_3C00 cal, DMA1_Ch5, 1.25M baud, IWDG). */
        }
        part def Crate_k2focCore {
            doc /* Shared #![no_std] 2-phase Park/SVPWM, 144 MHz step-PLL, LESO, FWC, voltage-ellipse, 28.571 kHz SIL plant. */
        }
        part def Crate_k2focFw {
            doc /* RV32IMACF bare-metal CH32V303CBT6 firmware: <=35 us PB5 cutoff, 256 B DMA, 0x17 trace, 6 MHz HSE standby, 1.25M dynamic baud. */
        }
        part def Crate_k2mcuCore {
            doc /* Shared #![no_std] Klipper MCU engine: 1.25M auto-baud, 25 kHz TIMER0 PWM, McuThermalGuard, CS1237 prtouch, z_align, transparent_send. */
        }
        part def Crate_k2mcuFw {
            doc /* ARM Cortex-M4F bare-metal GD32F303 firmware (k2mc_001_002 & k2nz_001_002, <=96 KiB Bank 0 zero-wait, 2-regime McuThermalGuard, EXTI ButtonsGroup). */
        }
        part def Crate_k2rfidCore {
            doc /* Shared #![no_std] FM175XX ISO14443A/Mifare/NTAG stack, AES-128-ECB, 40 B Creality spool + 0x15 NDEF/OpenPrintTag/Spoolman decoder. */
        }
        part def Crate_k2rfidFw {
            doc /* ARM Cortex-M23 bare-metal GD32E230 firmware (k2r0_010_004, 12,232 B, DMA_CH2 + 10 ms TIMER5 WFI, FM175XX PowerDown, PA6 notify, FWDGT). */
        }

        part def K2SoftwareStack {
            part kernel : LinuxKernel618;
            part k2bin : Crate_k2bin;
            part k2init : Crate_k2init;
            part k2klippy : Crate_k2klippy;
            part k2fast : Crate_k2fast;
            part k2chelper : Crate_k2chelper;
            part k2prtouch : Crate_k2prtouch;
            part k2pa : Crate_k2pa;
            part k2vision : Crate_k2vision;
            part k2busd : Crate_k2busd;
            part k2raker : Crate_k2raker;
            part k2gcode : Crate_k2gcode;
            part k2screen : Crate_k2screen;
            part k2cam : Crate_k2cam;
            part k2beltCore : Crate_k2beltCore;
            part k2beltFw : Crate_k2beltFw;
            part k2focCore : Crate_k2focCore;
            part k2focFw : Crate_k2focFw;
            part k2mcuCore : Crate_k2mcuCore;
            part k2mcuFw : Crate_k2mcuFw;
            part k2rfidCore : Crate_k2rfidCore;
            part k2rfidFw : Crate_k2rfidFw;

            // Zero-IPC Wait-Free Host Telemetry Bridge (CPU1 -> CPU0)
            interface linkWaitFree : WaitFreeHostTelemetryLink
                connect k2klippy.telemetryOut to k2raker.telemetryIn;
        }
    }

    // =========================================================================
    // 6. SYSTEM-LEVEL HARDWARE <-> SOFTWARE ALLOCATIONS
    // =========================================================================
    package SystemDeployment {
        private import PhysicalArchitecture::*;
        private import SoftwareArchitecture::*;

        allocation def ComputeAllocation;

        part k2PlusSystem : K2PrinterPhysicalAssembly;
        part k2Software : K2SoftwareStack;

        // CPU1: Isolated Hard Real-Time Motion Plane (SCHED_FIFO 50/80, mlockall, 0 JSON)
        allocation allocKlippy : ComputeAllocation allocate k2Software.k2klippy to k2PlusSystem.hostSoC.cpu1;
        allocation allocFast : ComputeAllocation allocate k2Software.k2fast to k2PlusSystem.hostSoC.cpu1;
        allocation allocChelper : ComputeAllocation allocate k2Software.k2chelper to k2PlusSystem.hostSoC.cpu1;
        allocation allocPrtouch : ComputeAllocation allocate k2Software.k2prtouch to k2PlusSystem.hostSoC.cpu1;
        allocation allocPa : ComputeAllocation allocate k2Software.k2pa to k2PlusSystem.hostSoC.cpu1;
        allocation allocVision : ComputeAllocation allocate k2Software.k2vision to k2PlusSystem.hostSoC.cpu1;

        // CPU0: Control Plane, Network, UI, Camera, RS485 Arbiter (irqaffinity=0)
        allocation allocInit : ComputeAllocation allocate k2Software.k2init to k2PlusSystem.hostSoC.cpu0;
        allocation allocRaker : ComputeAllocation allocate k2Software.k2raker to k2PlusSystem.hostSoC.cpu0;
        allocation allocBusd : ComputeAllocation allocate k2Software.k2busd to k2PlusSystem.hostSoC.cpu0;
        allocation allocGcode : ComputeAllocation allocate k2Software.k2gcode to k2PlusSystem.hostSoC.cpu0;
        allocation allocScreen : ComputeAllocation allocate k2Software.k2screen to k2PlusSystem.hostSoC.cpu0;
        allocation allocCam : ComputeAllocation allocate k2Software.k2cam to k2PlusSystem.hostSoC.cpu0;

        // Bare-Metal Step-Gen MCUs (GD32F303 @ 120 MHz)
        allocation allocMainMcu : ComputeAllocation allocate k2Software.k2mcuFw to k2PlusSystem.mainMcu;
        allocation allocNozzleMcu : ComputeAllocation allocate k2Software.k2mcuFw to k2PlusSystem.nozzleMcu;

        // Bare-Metal Closed-Loop FOC Servos (CH32V303 @ 144 MHz)
        allocation allocFocX : ComputeAllocation allocate k2Software.k2focFw to k2PlusSystem.focX;
        allocation allocFocY : ComputeAllocation allocate k2Software.k2focFw to k2PlusSystem.focY;
        allocation allocFocZ : ComputeAllocation allocate k2Software.k2focFw to k2PlusSystem.focZ;
        allocation allocFocZ1 : ComputeAllocation allocate k2Software.k2focFw to k2PlusSystem.focZ1;
        allocation allocFocE : ComputeAllocation allocate k2Software.k2focFw to k2PlusSystem.focE;

        // Bare-Metal Auxiliary RS485 Nodes (2x CH32V003 Belt Tensioners + GD32E230 Side-Spool RFID)
        allocation allocBeltX : ComputeAllocation allocate k2Software.k2beltFw to k2PlusSystem.beltTensionerX;
        allocation allocBeltY : ComputeAllocation allocate k2Software.k2beltFw to k2PlusSystem.beltTensionerY;
        allocation allocSideRfid : ComputeAllocation allocate k2Software.k2rfidFw to k2PlusSystem.sideRfidReader;
    }

    // =========================================================================
    // 7. MASTER REQUIREMENTS HIERARCHY (ACCURACY, PRECISION, PERFORMANCE, SAFETY)
    // =========================================================================
    package Requirements {
        private import DomainTypes::*;
        private import PhysicalArchitecture::*;
        private import ParametricErrorBudgets::*;
        private import SystemDeployment::*;

        // --- 7.1 Dimensional Accuracy (Trueness to CAD) ---
        requirement def <'REQ-ACC-001'> XyDimensionalTruenessReq {
            doc /*
             * Printed XY external and internal features across the 350x350 mm bed
             * shall achieve <= 35 um RSS dimensional accuracy on a 100 mm span via
             * optical CMM skew/shrinkage/bore calibration and thermo-mechanical comp.
             * Status: Planned (Project 2 + Thermo-Mechanical Drift initiative).
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint { sys.xyDimensionalError_um <= 35.0 }
        }

        requirement def <'REQ-ACC-002'> InSituOpticalCmmCalibrationReq {
            doc /*
             * NOZZLE_CAM_METROLOGY_CAL shall measure frame XY orthogonality skew,
             * per-slot (scale_x, scale_y) shrinkage, and inner-bore pull-in in < 90 s
             * at 20.6 um/px, clamping scale in [0.985, 1.020] and skew in [-0.015, +0.015] rad,
             * and bypassing machine-coordinate operations (homing/chute/wipe/cutter).
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxCalTime_s : Real = 90.0;
        }

        requirement def <'REQ-ACC-003'> ZFirstLayerAccuracyReq {
            doc /*
             * First-layer nozzle height shall remain within <= 15 um RSS across the
             * printed footprint, combining CS1237 PRTouch, cumulative dual-Z tilt,
             * adaptive mesh, hot-nozzle quadratic elongation, and optical Z_ADJUST.
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint { sys.zFirstLayerError_um <= 15.0 }
        }

        requirement def <'REQ-ACC-004'> ChamberThermoMechanicalDriftReq {
            doc /*
             * [NEW ARCHITECTURE GAP] Across 20..65 degC chamber temperatures, the
             * control stack shall compensate leadscrew Z thermal growth and gantry XY
             * thermal expansion, and enforce bed thermal-soak stability (< 10 um warp)
             * before locking final Z0 and mesh profiles.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxChamberDriftZ_um : Real = 10.0;
            attribute maxChamberDriftXY_um : Real = 12.0;
        }

        // --- 7.2 Precision & Repeatability ---
        requirement def <'REQ-PREC-001'> ZHomeRepeatabilityReq {
            doc /*
             * Warm SMART_HOME_Z single load-cell tap shall maintain <= 2.5 um std-dev
             * (live measured: < 1.0 um warm tap, 2.3 um PRTouch probing on k2mcu-fw)
             * and auto-fallback to cold KZ_ALIGN_BOTTOM + Z_TILT if drift > 0.35 mm.
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint { sys.zHomeRepeatability_um <= 2.5 }
        }

        requirement def <'REQ-PREC-002'> CoreXyServoTrackingAndSymmetryReq {
            doc /*
             * Matched CoreXY FOC servos (0x81/0x82) shall maintain <= 3.0 um RMS
             * tracking error at 250 mm/s @ 10,000 mm/s^2 with <= 0.5 um A/B asymmetry
             * (live measured: X=2.36 um, Y=2.70 um, asymmetry=0.34 um).
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint : CoreXyServoSymmetryConstraint {
                in rmsErrA_um = 2.36;
                in rmsErrB_um = 2.70;
                in maxSingleAxisRms_um = 3.0;
                in maxAsymmetry_um = 0.5;
            }
        }

        requirement def <'REQ-PREC-003'> SurfaceFinishAndVfaSuppressionReq {
            doc /*
             * [NEW ARCHITECTURE GAP] Closed-loop FOC servos (k2foc-fw) shall suppress
             * 50-pole-pair cogging harmonics, current-offset ripple, and 2.0 mm GT2
             * belt-tooth ripple (VFA) via calibrated harmonic feedforward & speed-loop
             * biquad notch filters verified by LIS2DW PSD and 20.6 um/px optical audit.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute minTopSurfaceFusionScore : Real = 0.98;
        }

        // --- 7.3 Motion Dynamics & Trajectory Fidelity ---
        requirement def <'REQ-DYN-001'> SpatialInputShapingAndDecouplingReq {
            doc /*
             * 2D position-dependent spatial shaping (Project 3) shall map f(x,y),
             * zeta(x,y), and cross-axis yaw coupling alpha_xy/alpha_yx across a 5-point
             * grid in < 25 s, replacing 5-pulse 3hump_ei with 3-pulse MZV while strictly
             * preserving constant global group delay T_ref and zero DC cross-axis gain.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxCalTime_s : Real = 25.0;
        }

        requirement def <'REQ-DYN-002'> G2SplineAndCoreXyDiamondEnvelopeReq {
            doc /*
             * k2fast shall enforce the 24 V 2-phase voltage-ellipse CoreXY diamond
             * envelope (unlocking up to sqrt(2)x orthogonal thrust while preventing
             * high-speed saturation up to 800 mm/s) and support tolerance-bounded G2
             * quintic/clothoid corner blending (<= 15 um outer walls, <= 50 um inner)
             * with exact filament mass conservation (Project 4).
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint { sys.maxPrintVelocity_mm_s >= 800.0 }
        }

        // --- 7.4 Extrusion, Viscoelastic Rheology & Closed-Loop Learning ---
        requirement def <'REQ-RHEO-001'> SyncedViscoelasticExtrusionReq {
            doc /*
             * Extrusion kinematics shall model Carreau shear-thinning (EXPONENT n),
             * high-flow droop (BETA), XY-shaper-synchronized (E_X, E_Y) convolution,
             * 2-state Maxwell viscoelastic relaxation, and FOC servo delay offset
             * (tau_E - tau_XY) with 0 ULP filament mass conservation.
             * Status: Completed & Live-Verified (Project 1 + Project 5 Phase 1).
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint : FilamentMassConservationConstraint {
                in eX_mm = 0.5;
                in eY_mm = 0.5;
                in eTotal_mm = 1.0;
                in maxDrift_mm = 0.000000001;
            }
        }

        requirement def <'REQ-RHEO-002'> ZeroWasteSensorFusedCalibrationReq {
            doc /*
             * SMART_PRIME_CAL shall extract shear-thinning n, max-flow ceiling, moisture
             * pops, and 2-state viscoelastic constants from existing chute purge flow
             * (0 mm extra waste), fused with optical Zone A/B calibration and confidence-
             * gated (+/-1.5% EMA) print-to-print slot learning from POST_PRINT_SURFACE_AUDIT.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxPerPrintSlotEmaStepPct : Real = 1.5;
        }

        requirement def <'REQ-RHEO-003'> DualSensorFaultFusionAndViscosityAdaptReq {
            doc /*
             * ExtrusionHealthMonitor shall fuse 800 Hz CS1237 nozzle force with 022
             * extruder FOC iq/z3 to distinguish nominal flow, upstream spool/CFS tangle,
             * downstream partial clog, and hobbed-gear slip — and evolve toward bounded
             * online flow/viscosity micro-adaptation during long multi-hour prints.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute modelFitR2Min : Real = 0.90; // Live measured R^2 = 0.950
        }

        // --- 7.5 Thermal Stability & Predictive Cooling ---
        requirement def <'REQ-THERM-001'> PredictiveHotendThermalControlReq {
            doc /*
             * Lookahead volumetric-flow and part-fan convective feedforward with online
             * (K_flow, K_fan) adaptation shall hold hotend temperature within <= 0.5 degC
             * RMS under 0..100% fan steps (live measured: 0.297 degC RMS, -0.000 degC mean).
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint { sys.hotendTempRms_degC <= 0.5 }
        }

        requirement def <'REQ-THERM-002'> PredictiveFanLeadAndVoxelCoolingReq {
            doc /*
             * k2fast/k2klippy shall pre-advance M106 part-fan speed increases by measured
             * tach spin-up lag (~0.95 s) synchronized with heater feedforward, and maintain
             * a 128x128 (~2.7 mm, 64 KiB) 2D thermal-decay voxel observer to pace only
             * locally hot spires/overhangs without slowing cool full-plate layers (Project 5 Ph2).
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute voxelGridRamMax_KiB : Real = 64.0;
        }

        // --- 7.6 Real-Time Determinism, Throughput & Resource Budgets ---
        requirement def <'REQ-RT-001'> HardRealTimeCoreIsolationReq {
            doc /*
             * CPU1 shall run k2klippy exclusively at SCHED_FIFO 50/80 with mlockall,
             * irqaffinity=0, rcu_nocbs=1, <= 15% CPU1 utilization (live: 2-8%),
             * 0 serde_json allocations on CPU1, 0 MCU packet retransmits/invalid bytes,
             * and >= 75% free host RAM (live: ~399 MiB / 483 MiB = 82.5% free).
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxCpu1UtilPct : Real = 15.0;
            attribute minFreeRamPct : Real = 75.0;
        }

        requirement def <'REQ-RT-002'> FastWarmPrintStartReq {
            doc /*
             * Warm-start Z homing & leveling (SMART_HOME_Z) shall complete in <= 15.0 s
             * (live: 9.8-15.0 s vs ~103 s cold), and cold OS boot to Klipper Ready shall
             * complete in <= 10.0 s with 0 eMMC writes/s at idle.
             */
            subject sys : K2PrinterPhysicalAssembly;
            require constraint { sys.warmStartZTime_s <= 15.0 }
        }

        requirement def <'REQ-RT-003'> Rs485AndTransparentBusIntegrityReq {
            doc /*
             * All shared /dev/ttyS5 motor TX frames shall remain <= 96 B with 6 ms settle
             * after >=100 B replies (0xCC ASCII shell forbidden); all nozzle_mcu
             * transparent_send and 0x17 trace chunks shall remain <= 60 B (58 B trace chunks).
             */
            subject sys : K2PrinterPhysicalAssembly;
        }

        // --- 7.7 Safety, Fail-Closed Protection & Unbrickable Recovery ---
        requirement def <'REQ-SAFE-001'> HardwareThermalAndPowerSafetyReq {
            doc /*
             * k2mcu-fw shall apply deterministic INITIAL_PINS (all heaters/fans OFF) before
             * USART/IWDG, enforce real hardware MCU shutdown (never Creality fakeshutdown)
             * on ADC out-of-range, enforce 500 ms IWDG, and k2klippy shall trip M112 on
             * thermistor step-discontinuity (VerifyHeater::check_sample_jump) and fan-tach loss.
             */
            subject sys : K2PrinterPhysicalAssembly;
        }

        requirement def <'REQ-SAFE-002'> FocHardwareAndCalibrationSafetyReq {
            doc /*
             * k2foc-fw shall enforce <= 35 us ISR-level PB5 ~EN power-stage cutoff, preserve
             * 0x0802_2B00/0x0802_2C00 factory calibration strictly read-only (0 flash-write
             * instructions, opcode 0x07 rejected), block 0x5E speed-loop FAL on X/Y, enforce
             * 50 mOhm vs 20 mOhm shunt resistance self-check, and arm 45 s comms-deadman
             * auto-DFU fallback alongside < 1 ms host PE12 (GPIO 140) 24 V kill.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxPb5Cutoff_us : Real = 35.0;
        }

        requirement def <'REQ-SAFE-003'> AtomicAbOsAndBootloaderSafetyReq {
            doc /*
             * OS updates (USB OTA and deploy-os) shall write strictly to the inactive eMMC
             * A/B slot with page-cache-dropped MD5 verification, never touch U-Boot flash,
             * never emit quotes in U-Boot boot_normal, and isolate /overlay/k2os from stock.
             */
            subject sys : K2PrinterPhysicalAssembly;
        }

        // --- 7.8 Efficiency, Portability & Modularity ---
        requirement def <'REQ-PWR-001'> DeepIdlePowerEfficiencyReq {
            doc /*
             * Idle standby shall lock T113-i at 288 MHz @ 0.90 V (0 sugov thrashing),
             * transition all 5 FOC drives to WFE/EXTI11 + 6 MHz HSE standby (-40..58% die
             * heat rise) with RS-485 auto-demote to 230.4 kbps, unbind USB0 k2cam & PF2
             * nozzle-cam (0% CPU, 0 USB IRQs/s), park unplugged eth0 (RTL8201F BMCR_PDOWN),
             * dim/sleep LCD via PWM5 + simplefb TCON0/display-clock blanking (clk_ignore_unused
             * removed so unused boot PLLs gate off), put CS1237/LIS2DW/FM175XX into low-power
             * sleep, toggle wlan0 802.11 power_save on idle/wake, and coalesce deep-idle timers.
             */
            subject sys : K2PrinterPhysicalAssembly;
        }

        requirement def <'REQ-PORT-001'> MultiModelAndModularCrateArchitectureReq {
            doc /*
             * Full open-source stack (k2os + k2host + k2mcu-fw + k2foc-fw) shall validate
             * across K2 Plus (F008), K2 (F021 incl. PC1 TMC2208 Z), and K2 Pro (F012), plus
             * multi-box CFS (0x01..0x04) and AC-pull PLR_RESUME. New precision algorithms
             * shall be factored into pure, host-testable library crates rather than expanding
             * k2klippy monolith files (k2klippy monolith split tracked for a separate PR).
             * Automated SysML parity enforced by tools/check_sysml.py & tests/test_sysml_model.py.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute minWorkspaceLineCoveragePct : Real = 80.5;
        }

        requirement def <'REQ-MAINT-001'> FilamentHandlingAndServiceCalibrationReq {
            doc /*
             * Filament load/unload and post-service recalibration (nozzle or heater block swap)
             * shall be fault-safe, deterministic, and exposed on the touchscreen Maintenance screen:
             *   - k2klippy wait_moves() shall stream lookahead steps incrementally ahead of
             *     estimated_print_time (flushing kin_flush_delay Input Shaper tails to
             *     need_step_gen_time) while poll_blocking_wait_preemption() runs
             *     Toolhead::maybe_calibrate_clocks() at ~1 Hz across M109/M190/M400/PID_CALIBRATE
             *     so secondary MCU clocks (nozzle_mcu) never trip StepperTooFarInPast.
             *   - check_and_propagate_mcu_shutdown() shall execute heater-off/SD-stop cleanup
             *     first, then collect serial stats, clock dump, and debug_read
             *     0xE000_ED30..0xE000_ED3C diagnostics (debug_result allowed in shutdown).
             *   - LOAD_FILAMENT, UNLOAD_FILAMENT (with CFS_PURGE_RETURN CONFIRM=1 before cutter
             *     travel and token-aware material matching with M106 after M109), and
             *     FILAMENT_CAL_CHUTE (live 800 Hz CS1237 SMART_PRIME_CAL MODE=chute_only) shall
             *     wrap execution in RUN_SAFE cleanup/sensor-restore handlers.
             *   - SHAPER_CALIBRATE and INPUTSHAPER without AXIS= shall sweep both X and Y axes.
             *   - k2raker/k2screen shall sync authoritative Slot E nozzle_temp, quote MATERIAL,
             *     guard FilamentBusy re-entry, and expose a 9-button confirmation-gated
             *     Nozzle & Heater Block Swap Maintenance grid.
             *   - Legacy PA_CAL_STATIC (used by Hark Mainsail's CFS Panel), PA_CAL_RUN, and
             *     _PA_AUTO delegate cleanly to FILAMENT_CAL_CHUTE / live 800 Hz CS1237
             *     SMART_PRIME_CAL MODE=chute_only inside RUN_SAFE.
             */
            subject sys : K2PrinterPhysicalAssembly;
            attribute maxLoadRetransmitBytes : Integer = 0;
            attribute maxShaperDefaultAxes : Integer = 2;
        }

        // Top-level system requirement composition & satisfaction bindings
        requirement k2SystemSpec {
            subject sys : K2PrinterPhysicalAssembly = k2PlusSystem;

            requirement rAcc001 : XyDimensionalTruenessReq;
            requirement rAcc002 : InSituOpticalCmmCalibrationReq;
            requirement rAcc003 : ZFirstLayerAccuracyReq;
            requirement rAcc004 : ChamberThermoMechanicalDriftReq;
            requirement rPrec001 : ZHomeRepeatabilityReq;
            requirement rPrec002 : CoreXyServoTrackingAndSymmetryReq;
            requirement rPrec003 : SurfaceFinishAndVfaSuppressionReq;
            requirement rDyn001 : SpatialInputShapingAndDecouplingReq;
            requirement rDyn002 : G2SplineAndCoreXyDiamondEnvelopeReq;
            requirement rRheo001 : SyncedViscoelasticExtrusionReq;
            requirement rRheo002 : ZeroWasteSensorFusedCalibrationReq;
            requirement rRheo003 : DualSensorFaultFusionAndViscosityAdaptReq;
            requirement rTherm001 : PredictiveHotendThermalControlReq;
            requirement rTherm002 : PredictiveFanLeadAndVoxelCoolingReq;
            requirement rRt001 : HardRealTimeCoreIsolationReq;
            requirement rRt002 : FastWarmPrintStartReq;
            requirement rRt003 : Rs485AndTransparentBusIntegrityReq;
            requirement rSafe001 : HardwareThermalAndPowerSafetyReq;
            requirement rSafe002 : FocHardwareAndCalibrationSafetyReq;
            requirement rSafe003 : AtomicAbOsAndBootloaderSafetyReq;
            requirement rPwr001 : DeepIdlePowerEfficiencyReq;
            requirement rPort001 : MultiModelAndModularCrateArchitectureReq;
            requirement rMaint001 : FilamentHandlingAndServiceCalibrationReq;
        }

        // Primary crate / subsystem satisfaction allocations (all 23 requirements covered;
        // rMaint001 co-implemented across k2klippy, k2raker, and k2screen)
        satisfy k2SystemSpec.rAcc001 by k2Software.k2fast;
        satisfy k2SystemSpec.rAcc002 by k2Software.k2vision;
        satisfy k2SystemSpec.rAcc003 by k2Software.k2prtouch;
        satisfy k2SystemSpec.rAcc004 by k2Software.k2fast;
        satisfy k2SystemSpec.rPrec001 by k2Software.k2prtouch;
        satisfy k2SystemSpec.rPrec002 by k2Software.k2focFw;
        satisfy k2SystemSpec.rPrec003 by k2Software.k2focCore;
        satisfy k2SystemSpec.rDyn001 by k2Software.k2chelper;
        satisfy k2SystemSpec.rDyn002 by k2Software.k2fast;
        satisfy k2SystemSpec.rRheo001 by k2Software.k2chelper;
        satisfy k2SystemSpec.rRheo002 by k2Software.k2pa;
        satisfy k2SystemSpec.rRheo003 by k2Software.k2klippy;
        satisfy k2SystemSpec.rTherm001 by k2Software.k2klippy;
        satisfy k2SystemSpec.rTherm002 by k2Software.k2fast;
        satisfy k2SystemSpec.rRt001 by k2Software.kernel;
        satisfy k2SystemSpec.rRt002 by k2Software.k2init;
        satisfy k2SystemSpec.rRt003 by k2Software.k2busd;
        satisfy k2SystemSpec.rSafe001 by k2Software.k2mcuFw;
        satisfy k2SystemSpec.rSafe002 by k2Software.k2focFw;
        satisfy k2SystemSpec.rSafe003 by k2Software.kernel;
        satisfy k2SystemSpec.rPwr001 by k2Software.k2focFw;
        satisfy k2SystemSpec.rPort001 by k2Software.k2bin;
        satisfy k2SystemSpec.rMaint001 by k2Software.k2klippy;
    }

    // =========================================================================
    // 8. BEHAVIORAL ARCHITECTURE (STATE MACHINES & CLOSED-LOOP PRINT FLOW)
    // =========================================================================
    package BehavioralArchitecture {
        private import DomainTypes::*;

        attribute def EvBootReady;
        attribute def EvStartPrint;
        attribute def EvPrepComplete;
        attribute def EvPauseRequested;
        attribute def EvResumeRequested;
        attribute def EvPrintCompleted;
        attribute def EvIdleTimeout600s;
        attribute def EvMotionOrGcodeWake;
        attribute def EvDeepSleepCommand;
        attribute def EvHardFaultOrM112;
        attribute def EvFirmwareRestart;

        state def PrinterSystemStateMachine {
            doc /*
             * Top-level appliance, real-time print, power-scaling, and fail-closed
             * safety state machine unified across k2klippy, k2foc-fw, k2mcu-fw, and k2screen.
             */
            entry; then ColdBoot;

            state ColdBoot {
                doc /* Linux 6.18.64 boot, k2init PID 1, k2mcu INITIAL_PINS, FOC wake 0x0E, <10 s to Ready. */
            }
            state Ready {
                doc /* Performance governor (1200 MHz) ready, heaters idle, steppers parked or zazen. */
            }
            state Preparing {
                doc /* Single heat cycle: SMART_HOME_Z (9.8-15 s warm or cold fallback), adaptive mesh, SMART_PRIME_CAL. */
            }
            state Printing {
                doc /* CPU1 SCHED_FIFO 50/80 S-curve + SyncedVe + thermal FF + ExtrusionHealthMonitor active. */
            }
            state Paused {
                doc /* Safe park, hotend hold/cooldown, CFS runout/clog/tangle intervention or PLR recovery. */
            }
            state PostPrintAudit {
                doc /* 20.6 um/px coaxial microscope POST_PRINT_SURFACE_AUDIT + PRINT_MODEL_REPORT + EMA slot update. */
            }
            state IdleStandby {
                doc /* T113-i 288 MHz @ 0.90 V, 5x FOC 6 MHz HSE, TCON0/USB0/eth0/PF2/LED off, CS1237/FM175XX sleep, 0 eMMC writes/s. */
            }
            state DeepSleep {
                doc /* [Opt-in Roadmap] PE12 (GPIO 140) cuts 24 V MCU/FOC rail (+0 degC rise); wakes via FIRMWARE_RESTART. */
            }
            state FaultShutdown {
                doc /* Hard MCU heater MOSFET cutoff (PC8/PC12/PB8 LOW), PB9 motor coast (<=35 us), M112 latched. */
            }

            transition tBootReady first ColdBoot accept EvBootReady then Ready;
            transition tStartPrep first Ready accept EvStartPrint then Preparing;
            transition tPrepPrint first Preparing accept EvPrepComplete then Printing;
            transition tPrintPause first Printing accept EvPauseRequested then Paused;
            transition tPauseResume first Paused accept EvResumeRequested then Printing;
            transition tPrintAudit first Printing accept EvPrintCompleted then PostPrintAudit;
            transition tAuditReady first PostPrintAudit accept EvBootReady then Ready;
            transition tReadyIdle first Ready accept EvIdleTimeout600s then IdleStandby;
            transition tIdleWake first IdleStandby accept EvMotionOrGcodeWake then Ready;
            transition tIdleDeep first IdleStandby accept EvDeepSleepCommand then DeepSleep;
            transition tDeepWake first DeepSleep accept EvFirmwareRestart then ColdBoot;
            transition tPrintFault first Printing accept EvHardFaultOrM112 then FaultShutdown;
            transition tPrepFault first Preparing accept EvHardFaultOrM112 then FaultShutdown;
            transition tFaultRecover first FaultShutdown accept EvFirmwareRestart then ColdBoot;
        }

        action def ClosedLoopPrintAndLearningPipeline {
            doc /*
             * End-to-end closed-loop precision print workflow uniting all 4 onboard
             * physical sensors from pre-print calibration through post-print slot learning.
             */
            first start;
            then action a1_ThermalAndZReference {
                doc /* Heat bed + nozzle 140 degC; SMART_HOME_Z warm tap (<15 s) or cold KZ_ALIGN_BOTTOM + Z_TILT. */
            }
            then action a2_CleanAndAdaptiveMesh {
                doc /* Cool-wipe + NOZZLE_CLEAR/PRTOUCH_SCRUB + adaptive mesh (incl. prime tower) + K2MeshGuard check. */
            }
            then action a3_SmartPrimeCalStage1_LoadCell {
                doc /* 800 Hz CS1237 chute staircase (0 mm extra waste): Carreau n, max_flow, moisture pops, 2-state VE. */
            }
            then action a4_SmartPrimeCalStage2_Optical {
                doc /* PF2 pre-warmed 20.6 um/px Zone A (Flow+Z) & Zone B (PA+Droop) + anti-ooze re-prime. */
            }
            then action a5_RealtimePrintControlLoop {
                doc /*
                 * Multi-rate closed-loop execution:
                 *   - 28.571 kHz: k2foc-fw d-q current PI + FWC + 4-PWM SVPWM
                 *   -  7.143 kHz: k2foc-fw step-PLL + Pos/Spd + LESO disturbance rejection
                 *   -  120 MHz hw: k2mcu-fw DWT stepgen + hard-shutdown ADC + IWDG
                 *   -  CPU1 RT: k2fast S-curve/diamond + k2chelper SyncedVe + thermal FF
                 *   -  1-10 Hz: ExtrusionHealthMonitor (iq_E x CS1237 2x2 fusion)
                 */
            }
            then action a6_PostPrintOpticalAuditAndLearning {
                doc /* POST_PRINT_SURFACE_AUDIT (top-skin fusion/gaps/ridges) -> +/-1.5% EMA update to hark_cfs_slots.json. */
            }
            then done;
        }

        action def HeaterBlockAndNozzleSwapPipeline {
            doc /*
             * Live-verified F008 K2 Plus (2026-12-21) heater cartridge and
             * 0.8 mm -> 0.4 mm nozzle swap, root-cause debug, software fixes, recalibration,
             * and touchscreen Maintenance workflow (Slot B persisted, Slot A safe fallback).
             */
            first start;
            then action s1_ForensicShutdownCapture {
                doc /*
                 * Captured shutdown nozzle_mcu directly on /dev/ttyS3 (DEBUG_READ=12, order=2):
                 * GET_CONFIG is_config=1 crc=0x327a090e is_shutdown=1 move_count=1408;
                 * GET_CLOCK=3690485027 (30.754042 s);
                 * last_stepper_diag[0]=0x00020000 (stepper_idx=0, count=2),
                 * waketime=0x6f55a726, now_err=0x6f6f1968, diff=-1667650 ticks (-13.897 ms);
                 * RCU_RSTSCK=0x10000000, reset_tag=0xface0003, CFSR=0, IPSR=0 (k2mcu-fw clean).
                 * Pre-fix M109 S240 overshoot=+7.132 degC, RMS=4.288 degC, bytes_retransmit=240.
                 */
            }
            then action s2_RootCauseFixesAndTests {
                doc /*
                 * Fixed: (1) incremental wait_moves() streaming + kin_flush_delay tail flush to
                 * need_step_gen_time (k2klippy/src/gcode.rs, motion.rs); (2) ~1 Hz
                 * maybe_calibrate_clocks() in poll_blocking_wait_preemption(); (3) post-cutoff
                 * shutdown diagnostics (debug_result allowed in shutdown, dump_debug(),
                 * debug_read 0xE000_ED30..0xE000_ED3C); (4) RUN_SAFE LOAD_FILAMENT,
                 * UNLOAD_FILAMENT (+ CFS_PURGE_RETURN CONFIRM=1, M106 after M109, mat_toks),
                 * and FILAMENT_CAL_CHUTE (SMART_PRIME_CAL MODE=chute_only); (5) 2-axis default
                 * SHAPER_CALIBRATE / INPUTSHAPER (X and Y); (6) k2raker/k2screen Slot E
                 * nozzle_temp sync, FilamentBusy re-entry guard, and 9-button Maintenance grid.
                 * Verified: full cargo test --workspace + k2mcu_sil (+400 ppm skew load purge
                 * and Input Shaper sweep) + k2screen Dark/Light layout invariants + 60 Python tests.
                 */
            }
            then action s3_ConfigUpdateAndPreflight {
                doc /*
                 * Updated printer-overrides.cfg (backup .bak-pre-swap): nozzle_diameter 0.8 -> 0.4,
                 * kept time_offset=0.0042 under [extruder], commented old PID (11.747/1.284/26.872)
                 * and old [input_shaper] (X 3hump_ei @ 84.8 Hz, Y mzv @ 40.2 Hz).
                 * Cold parity: extruder=16.32 degC, bed=15.77 degC, chamber=16.50 degC.
                 * MOTOR_FAULT_CHECK: X/Y/Z/Z1/E all ok.
                 * FAN_CHECK: part fan 17062 rpm (usual 15616); hotend fan 15676-16012 rpm.
                 */
            }
            then action s4_ExtruderPidBeforeLoad {
                doc /*
                 * NOZZLE_PID TARGET=240 FAN=102 SAVE=1 -> Kp=21.547, Ki=1.866, Kd=62.217.
                 * NOZZLE_PID_HIGH TARGET=290 FAN=102 SAVE=1 ->
                 * Kp_high_temp=22.771, Ki_high_temp=2.024, Kd_high_temp=64.044
                 * (vs prior defaults 16.443 / 1.370 / 49.329).
                 */
            }
            then action s5_LoadFilamentVerification {
                doc /*
                 * LOAD_FILAMENT SLOT=E (Generic PETG, 250 degC): completed cleanly ("Filament loaded",
                 * target=0, _STAGE='', filament_detected=true).
                 * nozzle_mcu: bytes_retransmit=0, bytes_invalid=0.
                 * mcu: bytes_invalid=0, bytes_retransmit=21 (1059 packets).
                 * Thermal: max_overshoot=2.642 degC, max_droop=1.938 degC, RMS=0.969 degC.
                 */
            }
            then action s6_ChuteRheologyCalibration {
                doc /*
                 * Legacy PA_CAL_STATIC / FLOW_CAL_STATIC hit stubbed PA_GAUGE_SETUP /
                 * TEST_PRESSURE_ADVANCE in k2klippy/src/gcode.rs; replaced by live
                 * SMART_PRIME_CAL MODE=chute_only (FILAMENT_CAL_CHUTE).
                 * Measured (22120 800 Hz CS1237 samples, R^2=0.995):
                 * chute_k0=0.0357 s * pa_scale=1.13 -> PA k0=0.0403 s,
                 * Carreau n=0.918 (vc=1.996 mm/s), tau_decay=0.0616 s,
                 * ve_w=0.277, ve_st=0.160 s, ve_lead=+0.0078 s,
                 * max_clean_Q=24.0 mm^3/s (knee=None). Saved to Slot E hark_cfs_slots.json.
                 */
            }
            then action s7_CleanTramMeshShaperAndPersist {
                doc /*
                 * NOZZLE_DEEP_CLEAN done.
                 * G28 Z: median -0.702500 mm (spread 0.007500 mm).
                 * Z_TILT_ADJUST: adj [+0.0060, +0.0318] mm, span 0.0225 mm.
                 * Post-tilt G28 Z: median +0.321324 mm (spread 0.002500 mm).
                 * BED_MESH_CALIBRATE (9x9, 81 pts): min=-0.416324 mm, max=+0.231176 mm, range=0.647500 mm.
                 * 2-axis INPUTSHAPER + SAVE_CONFIG (deployed Slot B):
                 * X: mzv @ 40.2 Hz (max_accel <= 4200 mm/s^2);
                 * Y: mzv @ 39.6 Hz (max_accel <= 4000 mm/s^2).
                 * MAINTENANCE_DONE ITEM=nozzle: 483.3 g -> 0.0 g (shaper_calibrate 8.5 h -> 0.0 h).
                 * deploy-os --persist-only: boot_normal persisted to Slot B (boot_safe=Slot A).
                 */
            }
            then done;
        }
    }

    // =========================================================================
    // 9. FOUR-TIER VERIFICATION & VALIDATION PYRAMID
    // =========================================================================
    package VerificationAndValidation {
        private import Requirements::*;
        private import SystemDeployment::*;

        verification def <'VER-TIER1-RUST'> RustWorkspaceUnitAndCoverageGate {
            doc /*
             * Tier 1: cargo test across all 21 crates (590+ Rust tests) +
             * tools/coverage.py --check ratchet + tools/check_sysml.py parity & repo-wide link check.
             */
            subject sys : PhysicalArchitecture::K2PrinterPhysicalAssembly = k2PlusSystem;
            objective {
                verify k2SystemSpec.rAcc002;
                verify k2SystemSpec.rDyn001;
                verify k2SystemSpec.rRheo001;
                verify k2SystemSpec.rRheo002;
                verify k2SystemSpec.rRheo003;
                verify k2SystemSpec.rTherm002;
                verify k2SystemSpec.rRt003;
                verify k2SystemSpec.rPort001;
                verify k2SystemSpec.rMaint001;
            }
            return verdict : VerdictKind;
        }

        verification def <'VER-TIER2-SIL-EMU'> SilPlantTwinAndSiliconEmulatorGate {
            doc /*
             * Tier 2: 28.571 kHz 2-phase PMSM SIL plant twin (k2foc-core/plant_sil.rs) and
             * full instruction-level silicon emulators across all 4 MCU families
             * (ch32v303_emu_dfu, ch32v003_emu_dfu, gd32f303_emu_dfu, gd32e230_emu_dfu).
             */
             * ARM Cortex-M4F silicon emulator (gd32f303_emu_dfu: CRC split, CS1237, IWDG).
             */
            subject sys : PhysicalArchitecture::K2PrinterPhysicalAssembly = k2PlusSystem;
            objective {
                verify k2SystemSpec.rSafe001;
                verify k2SystemSpec.rSafe002;
                verify k2SystemSpec.rPwr001;
                verify k2SystemSpec.rDyn002;
                verify k2SystemSpec.rMaint001;
            }
            return verdict : VerdictKind;
        }

        verification def <'VER-TIER3-QEMU'> Armv7QemuFullOsIntegrationGate {
            doc /*
             * Tier 3: nix run .#qemu-test — 16-check real ARMv7 Cortex-A7 Linux 6.18.64
             * SquashFS boot verifying k2bin single-inode, k2init SIGKILL recovery, k2klippy
             * CPU1 pinning, k2raker sendfile Mainsail, k2screen, fw_setenv, reboot persist.
             */
            subject sys : PhysicalArchitecture::K2PrinterPhysicalAssembly = k2PlusSystem;
            objective {
                verify k2SystemSpec.rRt001;
                verify k2SystemSpec.rSafe003;
            }
            return verdict : VerdictKind;
        }

        verification def <'VER-TIER4-HW'> LiveHardwareMetrologyAndEnduranceGate {
            doc /*
             * Tier 4: Live K2 Plus (F008) / K2 (F021) / K2 Pro (F012) physical prints:
             * 150-layer Benchy, 100 mm CMM coupon + micrometer verification, 800 mm/s
             * voltage-ellipse sprint, 60 degC chamber endurance, and AC-pull PLR_RESUME.
             */
            subject sys : PhysicalArchitecture::K2PrinterPhysicalAssembly = k2PlusSystem;
            objective {
                verify k2SystemSpec.rAcc001;
                verify k2SystemSpec.rAcc002;
                verify k2SystemSpec.rAcc003;
                verify k2SystemSpec.rAcc004;
                verify k2SystemSpec.rPrec001;
                verify k2SystemSpec.rPrec002;
                verify k2SystemSpec.rPrec003;
                verify k2SystemSpec.rDyn001;
                verify k2SystemSpec.rRheo002;
                verify k2SystemSpec.rRheo003;
                verify k2SystemSpec.rTherm001;
                verify k2SystemSpec.rTherm002;
                verify k2SystemSpec.rRt002;
                verify k2SystemSpec.rMaint001;
            }
            return verdict : VerdictKind;
        }
    }

    // =========================================================================
    // 10. ROADMAP TRADE STUDY & PRIORITY STEERING MATRIX
    // =========================================================================
    package RoadmapSteering {
        private import DomainTypes::*;

        part def RoadmapInitiative {
            attribute id : String;
            attribute title : String;
            attribute status : CalibrationMaturity;
            attribute primaryTargetReqs : String;
            attribute targetCrates : String;
            attribute estErrorReduction_um : Real;
            attribute speedGainPct : Real;
            attribute hardwareRisk : String;
        }

        analysis def <'TRADE-ROADMAP'> AccuracyPrecisionPerformancePriorityStudy {
            doc /*
             * Ranks future initiatives by quantitative impact on the XY/Z/Surface
             * accuracy & precision error budgets and throughput, subject to zero
             * regression in hard-RT safety and determinism.
             */

            part p2_OpticalCmm : RoadmapInitiative {
                :>> id = "INIT-01 (Roadmap P2)";
                :>> title = "20.6 um/px In-Situ Optical CMM Metrology & Closed-Loop Slot Learning";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-ACC-001, REQ-ACC-002, REQ-RHEO-002";
                :>> targetCrates = "k2vision, k2fast, k2klippy";
                :>> estErrorReduction_um = 150.0; // Eliminates dominant 0.10-0.25 mm skew+shrink+bore errors
                :>> speedGainPct = 0.0;
                :>> hardwareRisk = "Low (host CV + clamped affine transform)";
            }

            part p3_SpatialShaping : RoadmapInitiative {
                :>> id = "INIT-02 (Roadmap P3)";
                :>> title = "2D Constant-Group-Delay Spatial Input Shaping & Cross-Axis Decoupling";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-DYN-001, REQ-ACC-001";
                :>> targetCrates = "k2chelper, k2pa, k2klippy";
                :>> estErrorReduction_um = 30.0; // Replaces 3hump_ei with crisp MZV across 350x350 bed
                :>> speedGainPct = 10.0;
                :>> hardwareRisk = "Low (monotonicity-verified in k2chelper SIL)";
            }

            part p4_G2SplineDiamond : RoadmapInitiative {
                :>> id = "INIT-03 (Roadmap P4)";
                :>> title = "Error-Bounded G2 Quintic/Clothoid Corner Blending & Curve Reconstruction";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-DYN-002, REQ-ACC-001";
                :>> targetCrates = "k2fast, k2klippy";
                :>> estErrorReduction_um = 20.0; // Eliminates G0 chord facet chatter within <=15 um bound
                :>> speedGainPct = 18.0;        // Full sqrt(2)x CoreXY diamond + smooth corner cruise
                :>> hardwareRisk = "Low (mass-conservation & boundary-guard unit tests)";
            }

            part new_ThermoMechanical : RoadmapInitiative {
                :>> id = "INIT-04 (New SysML Gap)";
                :>> title = "Chamber Thermo-Mechanical Drift Model (Delta-Z/XY vs T_bed, T_chamber)";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-ACC-003, REQ-ACC-004";
                :>> targetCrates = "k2fast, k2klippy, k2prtouch";
                :>> estErrorReduction_um = 40.0; // Captures 42 um bed soak drift + 60 degC gantry growth
                :>> speedGainPct = 5.0;         // Replaces blind static heat soaks with equilibrium gate
                :>> hardwareRisk = "Low (read-only sensors + bounded kinematic offset)";
            }

            part p5p2_VoxelCooling : RoadmapInitiative {
                :>> id = "INIT-05 (Roadmap P5 Ph2)";
                :>> title = "Predictive Lookahead Part-Fan Lead (~0.95 s) & 2D 128x128 Voxel Thermal Observer";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-THERM-002, REQ-ACC-001";
                :>> targetCrates = "k2fast, k2klippy";
                :>> estErrorReduction_um = 25.0; // Prevents overhang curl & spire droop while keeping hotend <=0.3 degC
                :>> speedGainPct = 12.0;        // Avoids blunt whole-layer slowdowns
                :>> hardwareRisk = "Low (64 KiB RAM observer + synchronized heater FF)";
            }

            part new_FocVfaCogging : RoadmapInitiative {
                :>> id = "INIT-06 (New SysML Gap)";
                :>> title = "In-Servo FOC Cogging Harmonic Feedforward & GT2 Belt-Ripple VFA Suppression";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-PREC-003, REQ-PREC-002";
                :>> targetCrates = "k2foc-core, k2foc-fw, k2pa, k2vision";
                :>> estErrorReduction_um = 12.0; // Attacks sub-15 um glossy outer-wall VFA ripples
                :>> speedGainPct = 0.0;
                :>> hardwareRisk = "Medium (bare-metal FOC; gated by 28.571 kHz SIL + ch32_emu)";
            }

            part new_AdaptiveViscosity : RoadmapInitiative {
                :>> id = "INIT-07 (New SysML Gap)";
                :>> title = "Closed-Loop Online Extrusion Flow/Viscosity Micro-Adaptation (CS1237 x iq_E)";
                :>> status = CalibrationMaturity::PlannedRoadmap;
                :>> primaryTargetReqs = "REQ-RHEO-003, REQ-ACC-001";
                :>> targetCrates = "k2klippy, k2pa, k2fast";
                :>> estErrorReduction_um = 15.0; // Compensates filament diameter & viscosity drift mid-print
                :>> speedGainPct = 0.0;
                :>> hardwareRisk = "Low (strictly bounded +/-5% micro-trim with fault floor)";
            }

            part new_HostModularityAndParity : RoadmapInitiative {
                :>> id = "INIT-08 (Architecture Hygiene & Release Gate)";
                :>> title = "k2klippy Modularity Extraction + F021/F012 k2mcu-fw, Multi-CFS & PLR Validation";
                :>> status = CalibrationMaturity::InProgress;
                :>> primaryTargetReqs = "REQ-PORT-001, REQ-PWR-001, REQ-SAFE-003";
                :>> targetCrates = "k2klippy, k2mcu-fw, k2os";
                :>> estErrorReduction_um = 0.0;
                :>> speedGainPct = 0.0;
                :>> hardwareRisk = "Low (enables safe velocity for INIT-01..07)";
            }
        }
    }
}
