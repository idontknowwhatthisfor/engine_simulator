// Koenigsegg Agera R (2011-2014): Koenigsegg's own 5.0 L twin-turbo flat-plane V8 on E85, mid-mounted
// ahead of the 7-speed dual-clutch gearbox, rear-wheel drive. Engine, twin turbo, sound, gearing,
// exhaust, test targets and the engine type. Mesh: build_agera_r.py -> agera_r.mesh (built from the
// inline-4 model's parts).
#pragma once
#include "../../src/engine_type.hpp"

// Koenigsegg Agera R engine (Koenigsegg spec sheet): 5032 cc, 91.7 x 95.25 mm, 8.8:1, a 90 deg V8 with a
// flat-plane crank, aluminium block with a dry sump, DOHC 32 valves with variable cam timing, a carbon
// fibre intake plenum, two turbos (one per bank) at up to 1.4 bar. Flex fuel: on E85 it makes 1140 hp
// (850 kW) at 7100 rpm and 1200 N m at 4100 rpm, with over 1000 N m from ~2700 to ~7300 rpm (on 95 RON
// petrol the ECU pulls the boost and timing back to 960 hp). The simulator runs it on E85, the
// headline figures. Limiter 7500 rpm. The whole engine weighs 197 kg. Values Koenigsegg does not
// publish (inertia, friction, cam timing, turbo map, rod length) are estimates.
//
// As the RB26 (engines/nissan_rb26/): the physics has one turbo (src/physics.hpp turboParams) standing
// for the pair. The two equal turbos, each fed by one bank's four cylinders, run at the same shaft
// speed and boost, so the pair is one turbo with twice the flow (map flow, turbine nozzle, wastegate)
// and twice the rotating inertia. The exhaust layout draws both (exhaustLayout::turbo2).
engineParams koenigseggAgeraRParams() {
    engineParams P;                 // a car: the generic baseline, then the Agera R's own values
    P.bore = 0.0917;
    P.compression = 8.8;
    P.ivc = 240.0 * DEGR;           // intake closes ~60 deg after BDC
    P.evo = 482.0 * DEGR;           // exhaust opens ~58 deg before BDC
    P.burn = 48.0 * DEGR;           // pent-roof chamber, port injection
    P.mRecip = 0.58;                // forged piston, pin and 1/3 of the ~150 mm steel rod
    P.inertia = 0.17;               // the flat-plane crank, a light flywheel and the DCT's clutch drum
    P.vManifold = 5.0e-3;           // the carbon fibre plenum over the V
    P.throttleArea = 1.0e-2;        // twin ~80 mm throttles
    P.idleBase = 4.2e-5; P.idleMin = 3.2e-5; P.idleMax = 2.6e-4;  // a 5.0 L's worth of idle air
    P.idleRpm = 950.0;
    P.starterTorque = 240.0;
    P.starterMaxRpm = 320.0;
    P.revLimit = 7500.0; P.revResume = 7250.0;
    // dry sump, light alloy block: ~2.4 bar FMEP at the limiter
    P.fmepA = 1.0e5; P.fmepB = 0.10e5; P.fmepC = 0.02e5;
    P.afr = 9.8; P.lhv = 29.2e6;    // E85: about the same energy per kg of air as petrol, a cooler charge
    // calibrated with --engine-type agera-r --phystest (and --dyno) to Koenigsegg's 1200 N m at 4100 and
    // 850 kW at 7100
    P.veBase = 0.925; P.vePeak = 0.17; P.veRpm = 5500.0; P.veWidth = 5000.0;
    // pressure-wave tuning (estimates), weak on a turbo engine: ~0.30 m from the plenum through the
    // runner and port; each bank's 4-into-1 manifold into its turbine (measured on the drawn layout by
    // setupSim), a trace of scavenging
    P.ramLen = 0.30; P.ramDia = 0.050; P.ramGain = 0.03;
    P.scavGain = 0.01;
    P.sparkLow = 8.0; P.sparkHigh = 30.0; P.sparkFrom = 950.0; P.sparkSpan = 4000.0;
    P.fuelCutRpm = 1500.0;
    P.rpmScale = 8000.0;
    // the flat-plane crank: each bank is an inline-4 (no 1st-order force or couple), the two banks'
    // 2nd-order forces add sideways (the flat-plane V8's horizontal 2nd-order shake)
    P.counterweight = 0.0;
    P.blockMass = 197.0; P.blockRollInertia = 7.0;  // Koenigsegg: 197 kg, the whole engine
    P.mountFreqY = 13.0; P.mountFreqRoll = 10.0;    // stiff mounts: the engine carries the rear subframe

    // the pair of turbos as one (see above). Each a ~0.4 kg/s ball-bearing turbo; on full boost
    // (steady, on the dyno) from ~2750 rpm. The ECU holds 1.4 bar (on E85) to 7100 rpm, then trims it
    // to ~1.3 bar at the limiter, so the power peaks near 7100-7300 as on Koenigsegg's curve
    turboParams &T = P.turbo;
    T.boostMap = 241e3;             // 1.4 bar
    T.chargeMax = 0.0;
    T.boostFallRpm = 7100.0; T.boostTopRpm = 7500.0; T.boostTop = 234e3;
    T.inertia = 2 * 5.0e-5;
    T.maxRpm = 160000.0;
    T.prRef = 4.2; T.rpmRef = 140000.0;
    T.flowPeakRef = 0.26;
    T.chokeFall = 0.03;
    T.ductLA = 0.6 / (2 * 3.2e-3);  // two ~3 in inlets from the side scoops
    T.vCharge = 9.0e-3;             // two compressor outlets, the intercooler and the pipe to the throttles
    T.icDrop = 0.15e5;
    T.icEffStill = 0.55; T.icEffMoving = 0.85;
    T.bovArea = 2 * 6.0e-4;         // a blow-off valve on each side
    T.bovCrack = 20e3;
    T.etaC = 0.75; T.etaT = 0.70;
    T.turbineArea = 2 * 0.75e-3;
    T.wastegateArea = 2 * 2.2e-3;   // a wastegate on each manifold
    T.vExhaust = 3.6e-3;            // two 4-into-1 manifolds and turbine housings
    T.bearingLoss = 2 * 0.8e-6;
    T.knockRetard = 2.0;            // E85 resists knock
    T.tExhLight = 850.0; T.tExhFull = 1180.0;

    // the voice: the flat-plane V8's 4 x rpm / 60 note (500 Hz at 7500 rpm), each bank an inline-4
    // into its turbo, so a hard, raspy edge, through two catalysts and the big rear silencer to the one
    // centre tailpipe; both turbos' whistle and the blow-off valves' chatter, crackle on the overrun
    P.sound = soundParams();
    soundParams &S = P.sound;
    S.detailed = true;
    S.pipeLength = 2.6;             // manifolds, turbos, down pipes, catalysts, the silencer and the tip
    S.pipeLowHz = 2400.0; S.pipeResHz = 130.0; S.pipeResGain = 0.7;
    S.pipeReflect = 0.5;
    S.masterHz = 9500.0;
    S.flapOpenRpm = -1e6; S.flapShutGain = 1.0;  // no exhaust valve
    S.airboxHz = 180.0; S.intakeHowlHz = 750.0; S.intakeGain = 0.6;
    S.popRpm = 2500.0; S.popChance = 0.45;
    S.whineGain = 0.0;              // helical gears
    S.drive = 0.26;                 // set from --wav: peak ~0.81, as the other cars
    S.radiateHz = 200.0;
    S.burble = 2.4;
    S.burbleFadeFrom = 3500.0; S.burbleFadeSpan = 2500.0; S.burbleHigh = 0.45;
    S.tick = 0.12;
    S.turboGain = 0.3;              // the turbos' whistle and blow-off, well under the engine
    S.raspGain = 0.4;
    return P;
}

// Koenigsegg's 7-speed dual-clutch gearbox (Agera R). Koenigsegg does not publish the ratios: these are
// estimates, 1st to ~115 km/h and 7th tall enough that the car tops out against the air (Koenigsegg:
// 440 km/h theoretical) just under the limiter. Michelin Pilot Sport Cup on 345/30 R20 rears
// (0.357 m). 1435 kg dry (Koenigsegg) plus fluids and a 75 kg driver: 1590 kg. Cd ~0.37 on ~1.87 m^2
// with the rear wing (estimate). Rear-wheel drive with an electronic differential (the simulator
// has no grip limit)
drivetrainParams koenigseggAgeraRDriveParams() {
    drivetrainParams P;
    P.ratios = {0.0, 2.95, 2.18, 1.66, 1.32, 1.08, 0.91, 0.78};
    P.gears = 7;
    P.reverseRatio = 2.90;
    P.finalDrive = 2.85;
    P.wheelRadius = 0.357;
    P.carMass = 1590.0;
    P.wheelInertia = 4.2;           // forged aluminium wheels and carbon-ceramic discs
    P.efficiency = 0.90;            // a wet DCT, rear-wheel drive
    P.cdA = 0.69;
    P.crr = 0.012;
    P.clutchCapacity = 1600.0;      // the DCT's clutches, well above 1200 N m
    P.clutchStiffness = 900.0;
    P.inputInertia = 0.035;
    P.brakeDecel = 11.0;            // carbon-ceramic brakes on Cup tyres
    // dual clutch: power-on upshifts seamless, downshifts and take-off open and close the clutch
    P.shiftOpen = 0.03; P.shiftClose = 0.08;
    P.dualClutch = true;            // drawn with its two clutch packs
    P.seamlessUp = true;
    P.normalDown = 1300.0;
    P.sportUp = 7300.0; P.sportDown = 5000.0;
    P.matchHold = 0.3;
    P.openRpm = 1000.0; P.idleOpenRpm = 1100.0; P.biteSpan = 1500.0;
    P.launchPedal = 2800.0;         // launch control: the clutch bites near 3500-4000 rpm, on boost
    P.upBase = 2000.0; P.upPedal = 5300.0;  // full pedal: change up at 7300, just under the 7500 limiter
    P.upMargin = 300.0;
    P.downMax = 6800.0; P.kickRpm = 5000.0; P.kickMax = 6800.0; P.loadDownMax = 5500.0;
    P.pickRpm = 2800.0; P.pickMax = 6800.0;
    return P;
}

// --phystest targets (src/test_car.hpp): Koenigsegg's figures, with tolerance
carSpec koenigseggAgeraRCar() {
    carSpec S;
    S.name = "Koenigsegg Agera R 5.0 twin-turbo V8";
    S.dispLo = 5020; S.dispHi = 5045;
    S.crankLo = 150; S.crankHi = 380;
    S.flareLo = 1000; S.flareHi = 2400;
    S.idleLo = 880; S.idleHi = 1030;
    S.idleMapLo = 20; S.idleMapHi = 55;
    S.toLimiterLo = 0.25; S.toLimiterHi = 1.5;  // a light flat-plane crank: idle to 7500 in a blink
    S.liftLo = 800; S.liftHi = 1200;
    // the light crank against a 5.0 L's pumping losses: it stops quicker than a road car's
    S.coastLo = 0.4; S.coastHi = 3.0;
    S.sweepTo = 7500;
    S.torqueWhat = "peak torque (Koenigsegg: 1200 N m at 4100, E85)"; S.torqueLo = 1150; S.torqueHi = 1260;
    S.torqueRpmLo = 3500; S.torqueRpmHi = 5500;
    S.powerWhat = "peak power (Koenigsegg: 850 kW / 1140 hp at 7100, E85)"; S.powerLo = 825; S.powerHi = 880;
    S.powerRpmLo = 6500; S.powerRpmHi = 7500;
    // Koenigsegg: over 1000 N m from ~2700 to ~7300 rpm
    S.torqueAt = {{3000, 950, 1220}, {6000, 1100, 1250}, {7000, 1080, 1220}};
    S.powerAt = {{6000, 690, 790}, {7000, 810, 880}, {7500, 780, 870}};
    S.cylMaxLo = 120; S.cylMaxHi = 200;
    S.turboMaxLo = 90; S.turboMaxHi = 160;
    S.boostCheckRpm = 4000;
    S.spoolRpm = 3500; S.spoolLo = 0.3; S.spoolHi = 2.5;
    S.carWhat = "1590 kg with driver, 7-speed dual clutch, rear-wheel drive";
    // Koenigsegg: 0-100 km/h 2.8 s, 0-200 km/h ~7.5-8 s (0-300 km/h 14.53 s, the 2011 record run); the
    // simulator has no grip limit, so a launch comes out a little quicker than the rear tyres allow
    S.zeroTo100What = "0-100 km/h, no launch control (no grip limit)"; S.zeroTo100Lo = 2.0; S.zeroTo100Hi = 3.6;
    S.launchTo100What = "0-100 km/h, launch control (Koenigsegg: 2.8 s; no grip limit)"; S.launchTo100Lo = 1.9; S.launchTo100Hi = 3.2;
    // 0-200: the real car loses most to wheelspin in 1st and 2nd, which the simulator does not have
    S.zeroTo200What = "0-200 km/h (Koenigsegg: ~7.5-8 s; no grip limit)"; S.zeroTo200Lo = 4.8; S.zeroTo200Hi = 8.5;
    S.launchLo = 2500; S.launchHi = 6500;
    S.wotUpLo = 7000;
    S.lightUpLo = 2000; S.lightUpHi = 3600;
    S.hillPedal = 0.35; S.hillGrade = 0.25; S.flatGearLo = 3; S.flatGearHi = 7;
    S.dumpStalls = true;
    // 25% pedal is still ~250 kW in a 1590 kg car: far quicker than a road car's reverse
    S.reverseLo = -90; S.reverseHi = -5;
    return S;
}

// exhaust and intake, mesh space (mm, "up" is -y, the front of the car at -z, the gearbox at +z). The
// banks lean out 45 deg each way, bank A (cylinders 1-4) toward -x, bank B (5-8) toward +x; the exhaust
// ports on the outer sides, the intake runners in the valley. Each bank's four primaries curl down
// beside the block and back into a 4-into-1 manifold over its turbo; the turbos hang either side of
// the gearbox, behind the engine, compressor forward. Each turbine's down pipe runs back to its own
// catalyst; the two meet behind the gearbox in the big rear silencer, which feeds the Agera's single
// centre tailpipe. Intake: each compressor draws from a filter in the side scoop high on the rear
// flank; both blow up over the gearbox into the intercooler behind the plenum, and the cooled charge
// comes forward through the twin throttles into the carbon plenum on the V, which feeds the eight
// runners
exhaustLayout koenigseggAgeraRExhaust(const engineModel &e) {
    exhaustLayout L;
    const std::array<float, 4> INCONEL{0.44f, 0.41f, 0.39f, 1.f}, STEEL{0.55f, 0.53f, 0.50f, 1.f},
        ALU{0.62f, 0.62f, 0.60f, 1.f}, CARBON{0.09f, 0.09f, 0.10f, 1.f}, RUBBER{0.06f, 0.06f, 0.07f, 1.f},
        TIP{0.70f, 0.70f, 0.72f, 1.f}, BLACK{0.08f, 0.08f, 0.09f, 1.f};
    auto pipe = [&](std::vector<vec3> pts, float r0, float r1, std::vector<int> from, std::array<float, 4> c,
                    bool caps = false, int cyl = -1) {
        pipeSpec p;
        p.pts = pts; p.r0 = r0; p.r1 = r1; p.from = from; p.rgba = c; p.cyl = cyl;
        p.rough = 0.45f; p.metal = 0.8f;
        p.capStart = p.capEnd = caps;
        L.pipes.push_back(p);
        return static_cast<int>(L.pipes.size()) - 1;
    };
    const int N = static_cast<int>(e.cyls.size());
    const float BORE = e.cyls[0].bore, DECK = e.cyls[0].deckY;
    float zLo = 1e9f, zHi = -1e9f;
    for (const cylinderGeom &g : e.cyls) { zLo = std::min(zLo, g.zCentre); zHi = std::max(zHi, g.zCentre); }

    // turbo frame (src/turbo.hpp) -> mesh: shaft +x -> mesh -z (compressor forward), the frame turned
    // ROLL deg about the shaft. Its ports, in its own frame (see engines/inline4_fit/inline4_fit.hpp):
    // turbine inlet (45.7, -96.6, 64.1) facing -y, turbine outlet (0, 0, 0) facing -x, compressor inlet
    // (196.8, 0, 0) facing +x, compressor outlet (153.3, 68.5, -85.5) facing -z. Both are turned so
    // the turbine inlet faces up and outward, toward its bank's primaries: bank A's -30 deg, bank B's
    // +30 deg. The turbo is not symmetric, so the two bodies sit differently under inlets placed
    // symmetrically, either side of the gearbox (which is +-92 mm wide)
    struct turboFrame { vec3 x, y, z, at; };
    auto frame = [&](float rollDeg, const vec3 &inlet) {
        const float r = rollDeg * static_cast<float>(PI) / 180.f, sr = std::sin(r), cr = std::cos(r);
        turboFrame f;
        f.x = {0.f, 0.f, -1.f}; f.y = {-sr, cr, 0.f}; f.z = {cr, sr, 0.f};
        f.at = inlet - (f.x * 45.7f + f.y * -96.6f + f.z * 64.1f);
        return f;
    };
    auto local = [](const turboFrame &f, float x, float y, float z) { return f.at + f.x * x + f.y * y + f.z * z; };
    const float IN_X = 350.f, IN_Y = -40.f, IN_Z = zHi + 300.f;
    const turboFrame TA = frame(-30.f, {-IN_X, IN_Y, IN_Z}), TB = frame(30.f, {IN_X, IN_Y, IN_Z});
    L.turbo.on = L.turbo2.on = true;
    L.turbo.x = TA.x; L.turbo.y = TA.y; L.turbo.z = TA.z; L.turbo.at = TA.at;
    L.turbo2.x = TB.x; L.turbo2.y = TB.y; L.turbo2.z = TB.z; L.turbo2.at = TB.at;

    // per bank: four primaries out of the outer side of the head, down beside the block and back to the
    // 4-into-1 merge over the turbine inlet; the down pipe from the turbine outlet back to its catalyst
    const float CAT_X = 210.f, CAT_Y = 110.f, CAT_Z0 = IN_Z + 140.f, CAT_Z1 = CAT_Z0 + 170.f;
    std::vector<int> cats;
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? -1.f : 1.f;   // bank A toward -x, B toward +x
        const turboFrame &T = b == 0 ? TA : TB;
        const vec3 IN = local(T, 45.7f, -96.6f, 64.1f), UP = T.y * -1.f;  // the inlet, and the way it faces
        const vec3 MERGE = IN + UP * 45.f;
        std::vector<int> runners;
        for (int c = 0; c < N; c++) {
            if ((e.cyls[c].bank < 0.f) != (b == 0)) continue;
            float z = e.cyls[c].zCentre;
            vec3 port = cylPoint(e, c, sx * (0.5f * BORE + 18.f), DECK - 40.f);
            vec3 out = port + cylDir(e, c, sx, 0.2f) * 40.f;
            runners.push_back(pipe({port, out, {sx * 320.f, -90.f, z + 20.f},
                                    {sx * 335.f, -70.f, 0.55f * z + 0.45f * MERGE.z},
                                    MERGE + UP * 30.f + vec3{0.f, 0.f, 0.3f * (z - MERGE.z)}, MERGE},
                                   19.f, 20.f, {}, INCONEL, false, c));
        }
        int feed = pipe({MERGE, IN + UP * -6.f}, 32.f, 30.f, runners, INCONEL);
        // the turbine outlet faces back (frame -x = mesh +z): the down pipe, then the catalyst
        const vec3 O = T.at;
        int down = pipe({{O.x, O.y, O.z - 4.f}, {O.x, O.y, O.z + 30.f}, {0.5f * (O.x + sx * CAT_X), 0.5f * (O.y + CAT_Y), O.z + 80.f},
                         {sx * CAT_X, CAT_Y, CAT_Z0 - 30.f}, {sx * CAT_X, CAT_Y, CAT_Z0 + 5.f}},
                        36.f, 38.f, {feed}, STEEL);
        int cat = pipe({{sx * CAT_X, CAT_Y, CAT_Z0}, {sx * CAT_X, CAT_Y, CAT_Z1}}, 58.f, 58.f, {down}, ALU, true);
        L.pipes[cat].acoustic = pipeAcoustic::catalyst;
        cats.push_back(cat);
    }
    // behind the gearbox: each catalyst's pipe swings in to the silencer across the back of the car
    const float SIL_Y = 90.f, SIL_Z = CAT_Z1 + 160.f;
    std::vector<int> links;
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? -1.f : 1.f;
        links.push_back(pipe({{sx * CAT_X, CAT_Y, CAT_Z1 - 5.f}, {sx * CAT_X, CAT_Y, CAT_Z1 + 60.f},
                              {sx * 120.f, SIL_Y, SIL_Z - 40.f}, {sx * 40.f, SIL_Y, SIL_Z}},
                             40.f, 40.f, {cats[b]}, STEEL));
    }
    int join = pipe({{0.f, SIL_Y, SIL_Z - 10.f}, {0.f, SIL_Y, SIL_Z + 40.f}}, 52.f, 52.f, links, STEEL);
    int muf = pipe({{0.f, SIL_Y, SIL_Z + 35.f}, {0.f, SIL_Y, SIL_Z + 260.f}}, 120.f, 120.f, {join}, ALU, true);
    L.pipes[muf].acoustic = pipeAcoustic::silencer;
    // the Agera's single big centre tailpipe, in the middle of the rear diffuser
    {
        vec3 a{0.f, SIL_Y - 20.f, SIL_Z + 255.f}, b{0.f, SIL_Y - 40.f, SIL_Z + 340.f};
        int link = pipe({a, b}, 45.f, 45.f, {muf}, STEEL);
        pipe({{b.x, b.y, b.z - 5.f}, {b.x, b.y, b.z + 60.f}}, 62.f, 64.f, {link}, TIP, true);
        L.pipes.back().metal = 0.95f; L.pipes.back().rough = 0.2f;
        L.outlets.push_back({{b.x, b.y, b.z + 60.f}, {0.f, 0.f, 1.f}, 60.f});
    }

    // intake, cold side: each compressor inlet faces forward; a rubber hose runs forward, out low past
    // the primaries and up to the filter in the side scoop
    const float SCOOP_X = 470.f, SCOOP_Y = -380.f;
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? -1.f : 1.f;
        const turboFrame &T = b == 0 ? TA : TB;
        const vec3 CIN = local(T, 196.8f, 0.f, 0.f);
        int hose = pipe({CIN + vec3{0.f, 0.f, 4.f}, CIN + vec3{0.f, 0.f, -45.f}, {sx * SCOOP_X, CIN.y - 10.f, CIN.z - 110.f},
                         {sx * SCOOP_X, SCOOP_Y + 120.f, CIN.z - 150.f}, {sx * SCOOP_X, SCOOP_Y + 40.f, CIN.z - 160.f}},
                        38.f, 40.f, {}, RUBBER);
        L.pipes[hose].rough = 0.9f; L.pipes[hose].metal = 0.f;
        // the filter in the scoop
        L.boxes.push_back({{sx * SCOOP_X - 70.f, SCOOP_Y - 90.f, CIN.z - 240.f}, {sx * SCOOP_X + 70.f, SCOOP_Y + 40.f, CIN.z - 80.f},
                           BLACK, 0.85f, 0.f});
    }
    // the intercooler behind the plenum, over the gearbox
    const float IC_X = 220.f, IC_Y0 = -320.f, IC_Y1 = -210.f, IC_Z0 = zHi + 230.f, IC_Z1 = IC_Z0 + 200.f;
    L.boxes.push_back({{-IC_X + 30.f, IC_Y0 + 5.f, IC_Z0}, {IC_X - 30.f, IC_Y1 - 5.f, IC_Z1}, {0.10f, 0.10f, 0.11f, 1.f}, 0.8f, 0.4f});
    L.boxes.push_back({{-IC_X, IC_Y0, IC_Z0 - 5.f}, {-IC_X + 30.f, IC_Y1, IC_Z1 + 5.f}, ALU, 0.4f, 0.7f});
    L.boxes.push_back({{IC_X - 30.f, IC_Y0, IC_Z0 - 5.f}, {IC_X, IC_Y1, IC_Z1 + 5.f}, ALU, 0.4f, 0.7f});
    // hot side: each compressor outlet up into its end tank
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? -1.f : 1.f;
        const turboFrame &T = b == 0 ? TA : TB;
        const vec3 COUT = local(T, 153.3f, 68.5f, -85.5f), OUT = T.z * -1.f;
        const vec3 TANK{sx * (IC_X - 15.f), IC_Y1 + 5.f, 0.5f * (IC_Z0 + IC_Z1)};
        std::vector<vec3> pts = {COUT + OUT * -4.f, COUT + OUT * 30.f};
        if (b == 0) pts.push_back({COUT.x - 60.f, COUT.y - 60.f, COUT.z + 30.f});  // bank A's faces out and down: up round the turbo
        pts.push_back({sx * (IC_X + 40.f), -150.f, TANK.z});
        pts.push_back({TANK.x, TANK.y + 40.f, TANK.z});
        pts.push_back(TANK);
        pipe(pts, 30.f, 30.f, {}, ALU);
    }
    // the cooled charge forward from the core into the twin throttles at the back of the plenum
    const float PLEN_X = 110.f, PLEN_Y0 = -430.f, PLEN_Y1 = -330.f, PLEN_Z0 = zLo - 60.f, PLEN_Z1 = zHi + 60.f;
    for (int s = -1; s <= 1; s += 2) {
        const float x = 50.f * s, y = 0.5f * (PLEN_Y0 + PLEN_Y1);
        pipe({{x, IC_Y0 + 10.f, IC_Z0 + 40.f}, {x, IC_Y0 - 30.f, IC_Z0 + 10.f}, {x, y, PLEN_Z1 + 110.f}, {x, y, PLEN_Z1 + 50.f}},
             36.f, 36.f, {}, ALU);
        L.boxes.push_back({{x - 42.f, y - 42.f, PLEN_Z1 + 2.f}, {x + 42.f, y + 42.f, PLEN_Z1 + 50.f}, BLACK, 0.5f, 0.6f});
    }
    // the carbon plenum along the V, and each valley-side port's runner up into it
    L.boxes.push_back({{-PLEN_X, PLEN_Y0, PLEN_Z0}, {PLEN_X, PLEN_Y1, PLEN_Z1}, CARBON, 0.35f, 0.3f});
    for (int c = 0; c < N; c++) {
        const float sx = e.cyls[c].bank < 0.f ? 1.f : -1.f;  // the valley side of this head (local x)
        vec3 port = cylPoint(e, c, sx * (0.5f * BORE + 2.f), DECK - 45.f);
        vec3 top{-sx * 55.f, PLEN_Y1 - 5.f, e.cyls[c].zCentre};
        vec3 mid = port * 0.5f + top * 0.5f + vec3{0.f, -10.f, 0.f};
        int r = pipe({port, mid, top}, 23.f, 25.f, {}, CARBON);
        L.pipes[r].rough = 0.35f; L.pipes[r].metal = 0.2f;
    }
    return L;
}

const engineType &koenigseggAgeraRTunedType();  // --tuned yes, below

const engineType &koenigseggAgeraRType() {
    static const engineType T = [] {
        engineType t;
        t.id = "agera-r";
        t.aliases = "agera agerar agera_r koenigsegg koenigsegg-agera koenigsegg-agera-r v8 v8tt";
        t.name = "Koenigsegg Agera R";
        t.summary = "Koenigsegg Agera R: 5.0 L twin-turbo flat-plane V8, 5032 cc, 1140 hp on E85, 7-speed dual clutch, rear-wheel drive";
        t.label = "Koenigsegg 5.0 twin-turbo V8, 5032 cc (Agera R)";
        t.firingLabel = "1-5-3-7-4-8-2-6";
        t.windowTitle = "Koenigsegg Agera R 5.0 twin-turbo V8";
        t.credit = "Agera R V8 built from \"Inline-4 Engine\" by rafaelaraujo55, CC-BY-4.0";
        t.meshFile = "engines/koenigsegg_agera_r/agera_r.mesh";
        t.buildHint = "python3 -I engines/koenigsegg_agera_r/build_agera_r.py";
        t.bike = false;
        t.boost = builtInBoost::turbo;  // factory twin turbos: always on
        t.engine = koenigseggAgeraRParams;
        t.drive = koenigseggAgeraRDriveParams;
        t.physTest = physicsTestCar;
        t.car = koenigseggAgeraRCar;
        t.exhaust = koenigseggAgeraRExhaust;
        t.turboMeshFile = "engines/inline4_fit/turbo.mesh";
        t.turboBuildHint = "python3 -I engines/inline4_fit/build_turbo.py (needs make assets)";
        t.turboFallbackMeshFile = "engines/audi_rs3/rs3_turbo.mesh";
        t.turboCredit = "turbos: \"Car Turbocharger\" by ml-design, CC-BY-4.0";
        t.hudFiringLine = true;
        t.variants = {{"tuned", koenigseggAgeraRTunedType}};
        return t;
    }();
    return T;
}

// ---- --tuned yes: Agera RS specification, straight pipe --------------------------------------------------
// The Agera RS (2015-2018, 25 built) took the Agera R's engine further: Koenigsegg quotes 865 kW
// (1160 hp) at 7800 rpm and 1280 N m at 4100, with the limiter raised to 8250 rpm, in a car of 1395 kg
// dry (the Agera R: 1435 kg). Same 5032 cc, same 7-speed dual clutch. (Some RS cars, the 2017 record car
// among them, had the optional "1 MW" upgrade to 1000 kW; this is the standard RS.) It shares the stock
// mesh, so it keeps the bore and stroke. Here the exhaust after the turbos is a straight pipe: no
// catalysts, no silencer, 3.5 in pipe to a bigger centre tip
engineParams koenigseggAgeraRTunedParams() {
    engineParams P = koenigseggAgeraRParams();
    P.ivc = 246.0 * DEGR;           // longer intake cam: breathes at the top, for the power at 7800
    P.evo = 476.0 * DEGR;
    P.inertia = 0.16;               // lighter flywheel
    P.revLimit = 8250.0; P.revResume = 8000.0;
    // calibrated with --engine-type agera-r --tuned yes --phystest (and --dyno) to Koenigsegg's 1280 N m
    // at 4100 and 865 kW at 7800
    P.veBase = 0.95; P.vePeak = 0.17; P.veRpm = 5500.0; P.veWidth = 5000.0;
    P.sparkHigh = 30.0; P.sparkSpan = 4500.0;
    P.rpmScale = 9000.0;
    turboParams &T = P.turbo;
    T.boostMap = 246e3;             // ~1.45 bar
    // held to 5500 rpm, then trimmed to ~1.2 bar at the limiter: the torque falls away as on
    // Koenigsegg's figures (1280 N m at 4100, 865 kW = ~1060 N m at 7800)
    T.boostFallRpm = 5500.0; T.boostTopRpm = 8250.0; T.boostTop = 223e3;
    T.turbineArea = 2 * 0.80e-3;    // freer-flowing turbine housings
    // straight pipe, 3.5 in, no catalysts or silencer: the open pipe rings harder, louder, much more
    // crackle and a stronger rasp; the turbos' whistle and the blow-off valves come through too
    soundParams &S = P.sound;
    S.pipeLength = 2.1;
    S.pipeLowHz = 3400.0;
    S.pipeReflect = 0.68;
    S.popChance = 0.85;
    S.intakeGain = 0.8;
    S.burble = 3.2;
    S.turboGain = 0.6;              // the turbos louder through the open pipe: whistle, whoosh, blow-off
    S.raspGain = 0.5;
    S.drive = 0.107;               // set from --wav: peak ~0.81 (the straight pipe is far louder; the gain comes down)
    return P;
}

// the same 7-speed dual clutch and ratios on a taller final drive (estimate), so 7th tops out against the
// air near the power peak (~7800 rpm) instead of at ~7200, where the RS's boost is already trimmed; the
// shift points moved up for the 8250 limiter; 1395 kg dry plus fluids and a 75 kg driver
drivetrainParams koenigseggAgeraRTunedDriveParams() {
    drivetrainParams P = koenigseggAgeraRDriveParams();
    P.finalDrive = 2.64;
    P.carMass = 1550.0;
    P.wheelInertia = 4.0;           // the RS's lighter forged wheels
    P.sportUp = 8050.0; P.sportDown = 5400.0;
    P.upPedal = 6050.0;             // full pedal: change up at 8050, just under the 8250 limiter
    P.downMax = 7500.0; P.kickMax = 7500.0; P.loadDownMax = 6000.0;
    P.pickRpm = 3000.0; P.pickMax = 7500.0;
    return P;
}

carSpec koenigseggAgeraRTunedCar() {
    carSpec S = koenigseggAgeraRCar();
    S.name = "Koenigsegg Agera RS 5.0 twin-turbo V8 (straight pipe)";
    S.sweepTo = 8250;
    S.torqueWhat = "peak torque (Koenigsegg, Agera RS: 1280 N m at 4100)"; S.torqueLo = 1230; S.torqueHi = 1340;
    S.torqueRpmLo = 3500; S.torqueRpmHi = 5500;
    S.powerWhat = "peak power (Koenigsegg, Agera RS: 865 kW / 1160 hp at 7800)"; S.powerLo = 845; S.powerHi = 900;
    S.powerRpmLo = 7300; S.powerRpmHi = 8250;
    // the dyno steps 500 rpm here: 7500 stands for Koenigsegg's 7800 (~1060 N m there)
    S.torqueAt = {{3000, 1000, 1300}, {4000, 1230, 1330}, {6000, 1150, 1330}, {7500, 1040, 1140}};
    S.powerAt = {{7000, 820, 900}, {8000, 830, 895}};
    S.carWhat = "1550 kg with driver, 7-speed dual clutch, rear-wheel drive, straight pipe";
    S.zeroTo100What = "0-100 km/h, no launch control (Agera RS: ~2.8 s; no grip limit)"; S.zeroTo100Lo = 1.9; S.zeroTo100Hi = 3.5;
    S.launchTo100What = "0-100 km/h, launch control (Agera RS: ~2.8 s; no grip limit)"; S.launchTo100Lo = 1.8; S.launchTo100Hi = 3.1;
    S.zeroTo200What = "0-200 km/h (Agera RS: ~7 s; no grip limit)"; S.zeroTo200Lo = 4.5; S.zeroTo200Hi = 8.0;
    S.wotUpLo = 7700;
    return S;
}

// the straight pipe: the stock route, the catalysts and the rear silencer replaced by 3.5 in pipe, the
// down pipes and the links opened up to match, and a bigger blued titanium centre tip
exhaustLayout koenigseggAgeraRTunedExhaust(const engineModel &e) {
    exhaustLayout L = koenigseggAgeraRExhaust(e);
    const std::array<float, 4> STEEL{0.55f, 0.53f, 0.50f, 1.f}, BLUED{0.42f, 0.40f, 0.55f, 1.f};
    for (pipeSpec &p : L.pipes) {
        if (p.acoustic == pipeAcoustic::catalyst || p.acoustic == pipeAcoustic::silencer) {
            p.r0 = p.r1 = 45.f; p.rgba = STEEL; p.capStart = p.capEnd = false;
            p.acoustic = pipeAcoustic::automatic;
        } else if (p.r0 == 36.f && p.r1 == 38.f) { p.r0 = p.r1 = 42.f; }   // the down pipes, 3.25 in
        else if (p.r0 == 40.f && p.r1 == 40.f) { p.r0 = p.r1 = 45.f; }      // the links behind the gearbox
        else if (p.r0 == 52.f && p.r1 == 52.f) { p.r0 = p.r1 = 50.f; }      // the join
        else if (p.r0 == 45.f && p.r1 == 45.f) { p.r0 = p.r1 = 50.f; }      // the pipe to the tip
        else if (p.r0 == 62.f && p.r1 == 64.f) { p.r0 = 72.f; p.r1 = 74.f; p.rgba = BLUED; }
    }
    for (outletSpec &o : L.outlets) o.r = 70.f;
    return L;
}

const engineType &koenigseggAgeraRTunedType() {
    static const engineType T = [] {
        engineType t = koenigseggAgeraRType();
        t.id = "agera-r-tuned";
        t.name = "Koenigsegg Agera RS (straight pipe)";
        t.summary = "Koenigsegg Agera RS spec: 5.0 L twin-turbo V8, 1160 hp at 7800, 1280 N m, 8250 limiter, 1550 kg, straight pipe";
        t.label = "Koenigsegg 5.0 twin-turbo V8, 5032 cc, AGERA RS, STRAIGHT PIPE";
        t.windowTitle = "Koenigsegg Agera RS 5.0 twin-turbo V8 (straight pipe)";
        t.hudTag = "AGERA RS";
        t.engine = koenigseggAgeraRTunedParams;
        t.drive = koenigseggAgeraRTunedDriveParams;
        t.car = koenigseggAgeraRTunedCar;
        t.exhaust = koenigseggAgeraRTunedExhaust;
        t.variants.clear();  // a variant has no variants of its own
        return t;
    }();
    return T;
}

REGISTER_ENGINE(koenigseggAgeraRType, 14);
