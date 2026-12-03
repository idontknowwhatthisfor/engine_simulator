// Ferrari LaFerrari (2013-2016): the F140FE 6.3 L 65 deg V12, the Getrag 7-speed dual-clutch
// transaxle, rear-wheel drive. Engine, sound, gearing, exhaust, test targets and the engine type.
// Mesh: build_laferrari.py -> laferrari.mesh (built from the inline-4 model's parts).
//
// The LaFerrari is a hybrid: HY-KERS adds a 120 kW electric motor on the gearbox (963 CV and over
// 900 N m together). The simulator has no electric drive, so this is the V12 on its own (800 CV,
// 700 N m) in the car: its acceleration is slower than the real hybrid's.
#pragma once
#include "../../src/engine_type.hpp"

// F140FE: 6262 cc, 94 x 75.2 mm, 13.5:1, 588 kW (800 CV) at 9000 rpm, 700 N m at 6750 rpm, limiter
// 9250 rpm. Six shared crankpins 120 deg apart and a 65 deg V: each bank an even inline-6, the twelve
// firing 65 / 55 deg apart. Direct injection, variable-length intake runners, continuously variable
// cam phasing, dry sump. Values Ferrari does not publish (inertia, friction, cam timing, rod length,
// runner and header lengths) are estimates.
engineParams ferrariLaferrariParams() {
    engineParams P;                 // a car: the generic baseline, then the F140FE's own values
    P.bore = 0.094;
    P.compression = 13.5;
    P.ivc = 245.0 * DEGR;           // a long intake cam for 9000 rpm: closes 65 deg after BDC
    P.evo = 488.0 * DEGR;           // exhaust opens 52 deg before BDC
    P.burn = 42.0 * DEGR;           // direct injection, 13.5:1, a compact chamber
    P.mRecip = 0.46;                // forged piston, pin and 1/3 of the rod
    P.inertia = 0.17;               // a light crank for a V12, small twin-plate clutches
    P.vManifold = 2.6e-3;           // two plenums, one per bank, variable-length runners
    P.throttleArea = 2.2e-2;        // one drive-by-wire throttle per bank, big enough not to choke at 9000
    P.idleBase = 5.2e-5; P.idleMin = 3.9e-5; P.idleMax = 3.1e-4;  // a 6.3 L's worth of idle air
    P.idleRpm = 1000.0;
    P.starterTorque = 290.0;
    P.starterMaxRpm = 320.0;
    P.revLimit = 9250.0; P.revResume = 8950.0;
    // low friction for 9000 rpm: DLC-coated followers, dry sump, low-tension rings
    P.fmepA = 1.0e5; P.fmepB = 0.10e5; P.fmepC = 0.014e5;
    // calibrated with --engine-type laferrari --phystest (and --dyno) to Ferrari's 700 N m at 6750 rpm
    // and 588 kW at 9000
    P.veBase = 0.748; P.vePeak = 0.377; P.veRpm = 7600.0; P.veWidth = 3800.0;
    // pressure-wave tuning (estimates): the variable-length runners modelled at their long setting,
    // ~0.32 m, ramming at ~7000 rpm; 6-into-1 headers each bank (measured on the drawn layout)
    P.ramLen = 0.32; P.ramDia = 0.046; P.ramGain = 0.035;
    P.scavGain = 0.025;
    P.sparkLow = 10.0; P.sparkHigh = 32.0; P.sparkFrom = 1000.0; P.sparkSpan = 4500.0;
    P.fuelCutRpm = 1600.0;
    P.rpmScale = 10000.0;
    // each bank is an even inline-6: no free 1st- or 2nd-order force or couple
    P.counterweight = 0.0;
    P.blockMass = 225.0; P.blockRollInertia = 9.0;
    P.mountFreqY = 11.0; P.mountFreqRoll = 8.5;

    // the V12 shriek: the firing rate at 12 x rpm / 120 (925 Hz at 9250 rpm), smooth and dense, the
    // intake's howl, the exhaust bypass valves opening from ~4000 rpm, a light crackle on the overrun
    P.sound = soundParams();
    soundParams &S = P.sound;
    S.detailed = true;
    S.pipeLength = 2.0;             // headers, catalysts, mid pipes and the rear silencer
    S.pipeLowHz = 3400.0; S.pipeResHz = 200.0; S.pipeResGain = 0.6;
    S.pipeReflect = 0.5;
    S.masterHz = 14000.0;
    S.flapOpenRpm = 4000.0; S.flapSpan = 900.0;
    S.flapShutGain = 0.55;
    S.airboxHz = 240.0; S.intakeHowlHz = 1000.0; S.intakeGain = 1.0;
    S.popRpm = 3000.0; S.popChance = 0.4;
    S.whineGain = 0.0;
    S.drive = 0.15;
    S.radiateHz = 400.0;
    S.burble = 2.0;
    S.burbleFadeFrom = 3500.0; S.burbleFadeSpan = 3000.0; S.burbleHigh = 0.4;
    S.tick = 0.10;
    // twelve cylinders' exhaust strokes overlap even more than the LFA's ten: the rasp held at 0.4 as
    // there, or it drowns the firing note (src/sound.hpp raspThrough)
    S.raspGain = 0.4;
    return P;
}

// Getrag 7DCL750 7-speed dual clutch in the rear transaxle. Ratios and final drive are estimates
// (the F12's box, the final drive for the LaFerrari's 9250 rpm): 3.08 / 2.19 / 1.63 / 1.29 / 1.03 /
// 0.84 / 0.69, final 4.80 (7th at the limiter ~357 km/h, past the drag-limited top speed). Rear
// 345/30 ZR20 tyres (0.343 m), 1585 kg kerb (with the battery, which the simulator does not drive)
// plus a 75 kg driver. Cd ~0.29 with the active aero in low drag.
drivetrainParams ferrariLaferrariDriveParams() {
    drivetrainParams P;
    P.ratios = {0.0, 3.08, 2.19, 1.63, 1.29, 1.03, 0.84, 0.69};
    P.gears = 7;
    P.reverseRatio = 2.85;
    P.finalDrive = 4.80;
    P.wheelRadius = 0.343;
    P.carMass = 1660.0;
    P.wheelInertia = 4.0;           // forged wheels, carbon-ceramic discs
    P.efficiency = 0.90;            // a wet DCT, rear-wheel drive
    P.cdA = 0.58;
    P.crr = 0.012;
    P.clutchCapacity = 1100.0;      // the DCT's clutches, rated for the hybrid's 900+ N m
    P.clutchStiffness = 800.0;
    P.inputInertia = 0.03;
    P.brakeDecel = 11.0;            // carbon-ceramic brakes
    // dual clutch: power-on upshifts seamless, downshifts and take-off open and close the clutch
    P.shiftOpen = 0.03; P.shiftClose = 0.08;
    P.dualClutch = true;
    P.seamlessUp = true;
    P.normalDown = 1400.0;
    P.sportUp = 9050.0; P.sportDown = 6000.0;
    P.matchHold = 0.3;
    P.openRpm = 1100.0; P.idleOpenRpm = 1200.0; P.biteSpan = 1600.0;
    P.launchPedal = 3200.0;
    P.upBase = 2500.0; P.upPedal = 6550.0;  // full pedal: change up at 9050, just under the 9250 limiter
    P.upMargin = 300.0;
    P.downMax = 8600.0; P.kickRpm = 6500.0; P.kickMax = 8500.0; P.loadDownMax = 7000.0;
    P.pickRpm = 3000.0; P.pickMax = 8200.0;
    return P;
}

// --phystest targets (src/test_car.hpp): Ferrari's engine figures, with tolerance. The car's
// published 0-100 km/h (<3 s) and 0-200 km/h (<7 s) are with the electric motor: the windows here
// are for the V12 alone
carSpec ferrariLaferrariCar() {
    carSpec S;
    S.name = "Ferrari LaFerrari F140FE V12";
    S.dispLo = 6250; S.dispHi = 6275;
    S.crankLo = 150; S.crankHi = 380;
    S.flareLo = 1100; S.flareHi = 2800;
    S.idleLo = 920; S.idleHi = 1080;
    S.idleMapLo = 20; S.idleMapHi = 55;
    S.toLimiterLo = 0.3; S.toLimiterHi = 1.3;
    S.liftLo = 850; S.liftHi = 1250;
    S.coastLo = 0.4; S.coastHi = 3.0;
    S.sweepTo = 9250;
    S.torqueWhat = "peak torque (Ferrari: 700 N m at 6750)"; S.torqueLo = 675; S.torqueHi = 725;
    S.torqueRpmLo = 6000; S.torqueRpmHi = 7500;
    S.powerWhat = "peak power (Ferrari: 588 kW / 800 CV at 9000)"; S.powerLo = 570; S.powerHi = 605;
    S.powerRpmLo = 8500; S.powerRpmHi = 9250;
    S.torqueAt = {{4000, 560, 680}, {5000, 610, 700}, {8500, 600, 680}};
    S.powerAt = {{8500, 540, 605}, {9000, 560, 605}};
    S.carWhat = "1660 kg with driver, 7-speed dual clutch, rear-wheel drive, V12 only (no HY-KERS)";
    S.zeroTo100What = "0-100 km/h, no launch control (V12 only; no grip limit)"; S.zeroTo100Lo = 2.4; S.zeroTo100Hi = 3.8;
    S.launchTo100What = "0-100 km/h, launch control (Ferrari, hybrid: <3 s; V12 only, no grip limit)"; S.launchTo100Lo = 2.3; S.launchTo100Hi = 3.5;
    S.zeroTo200What = "0-200 km/h (Ferrari, hybrid: <7 s; V12 only)"; S.zeroTo200Lo = 6.0; S.zeroTo200Hi = 9.5;
    S.launchLo = 3000; S.launchHi = 7500;
    S.wotUpLo = 8600;
    S.lightUpLo = 2400; S.lightUpHi = 4000;
    S.hillPedal = 0.35; S.hillGrade = 0.25; S.flatGearLo = 3; S.flatGearHi = 7;
    S.coastDownLo = 1300; S.coastDownHi = 1800;
    // ~470 N m at idle from 6.3 L against the light 1st-gear load: a clutch dump in 1st bogs it, then
    // it drives away (it would stall a smaller engine)
    S.dumpStalls = false;
    S.reverseLo = -90; S.reverseHi = -5;
    return S;
}

// exhaust and intake, mesh space (mm, "up" is -y, the front of the car at -z, the gearbox at +z).
// The banks lean out 32.5 deg each way, bank A (cylinders 1-6) toward -x, bank B (7-12) toward +x;
// exhaust ports on the outer sides, intake in the valley. Each bank's 6-into-1 header drops down the
// side of the block to a collector and a catalyst, the two mid pipes run back (the left one through
// the bypass valve) into the rear silencer, and two big round tailpipes leave it high in the middle of
// the rear, above the diffuser. Intake: a plenum over each bank's runners in the V, fed from the front.
//
// straight: the tuned car's straight-pipe system (--tuned yes). The same headers and collectors, no
// catalysts, silencer or valve: the banks meet in an X-pipe under the gearbox, then two straight
// Inconel pipes to the two tips.
exhaustLayout ferrariLaferrariExhaustWith(const engineModel &e, bool straight) {
    exhaustLayout L;
    const std::array<float, 4> STEEL{0.58f, 0.56f, 0.53f, 1.f}, INCONEL{0.50f, 0.48f, 0.47f, 1.f}, ALU{0.62f, 0.62f, 0.60f, 1.f},
        BLACK{0.08f, 0.08f, 0.09f, 1.f}, CARBON{0.10f, 0.10f, 0.11f, 1.f}, TIP{0.20f, 0.20f, 0.21f, 1.f};
    auto pipe = [&](std::vector<vec3> pts, float r0, float r1, std::vector<int> from, std::array<float, 4> c,
                    bool caps = false, int cyl = -1) {
        pipeSpec p;
        p.pts = pts; p.r0 = r0; p.r1 = r1; p.from = from; p.rgba = c; p.cyl = cyl;
        p.rough = 0.4f; p.metal = 0.85f;
        p.capStart = p.capEnd = caps;
        L.pipes.push_back(p);
        return static_cast<int>(L.pipes.size()) - 1;
    };
    const int N = static_cast<int>(e.cyls.size());
    const float BORE = e.cyls[0].bore, DECK = e.cyls[0].deckY;
    const float LINE_Y = 250.f;     // height of the catalysts and mid pipes
    float zLo = 1e9f, zHi = -1e9f;
    for (const cylinderGeom &g : e.cyls) { zLo = std::min(zLo, g.zCentre); zHi = std::max(zHi, g.zCentre); }

    // headers: per bank, out of the outer side of the head, down the block and together at a collector
    // behind the back of the sump
    std::vector<int> cats;
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? -1.f : 1.f;
        const vec3 MERGE{sx * 245.f, 175.f, zHi + 70.f};
        std::vector<int> runners;
        for (int c = 0; c < N; c++) {
            if ((e.cyls[c].bank < 0.f) != (b == 0)) continue;
            float z = e.cyls[c].zCentre;
            vec3 port = cylPoint(e, c, sx * (0.5f * BORE + 20.f), DECK - 45.f);
            vec3 out = port + cylDir(e, c, sx, 0.25f) * 45.f;
            runners.push_back(pipe({port, out, {sx * 300.f, -40.f, z}, {sx * 285.f, 70.f, 0.6f * z + 0.4f * MERGE.z},
                                    {MERGE.x, MERGE.y - 45.f, 0.2f * z + 0.8f * MERGE.z}, MERGE},
                                   20.f, 21.f, {}, STEEL, false, c));
        }
        int col = pipe({MERGE, {MERGE.x, MERGE.y + 40.f, MERGE.z + 40.f}, {sx * 230.f, LINE_Y, MERGE.z + 130.f}}, 33.f, 35.f, runners, STEEL);
        if (straight) { cats.push_back(col); continue; }
        cats.push_back(pipe({{sx * 230.f, LINE_Y, MERGE.z + 125.f}, {sx * 230.f, LINE_Y, MERGE.z + 290.f}}, 60.f, 60.f, {col}, ALU, true));
        L.pipes.back().acoustic = pipeAcoustic::catalyst;
    }
    const float MUF_Z = zHi + 900.f, MUF_Y = 180.f;
    const float TIP_Y = MUF_Y - 40.f, TIP_X = 70.f;
    if (straight) {
        const std::array<float, 4> BLUED{0.40f, 0.38f, 0.56f, 1.f};
        const float X0 = zHi + 70.f + 330.f, X1 = X0 + 90.f;    // the X-pipe's merge, along the car
        std::vector<int> in;
        for (int b = 0; b < 2; b++) {
            const float sx = b == 0 ? -1.f : 1.f;
            float z0 = zHi + 70.f + 125.f;
            in.push_back(pipe({{sx * 230.f, LINE_Y, z0}, {sx * 220.f, LINE_Y, z0 + 90.f}, {sx * 60.f, LINE_Y, X0 - 30.f}, {0.f, LINE_Y, X0}},
                              36.f, 38.f, {cats[b]}, INCONEL));
        }
        int x = pipe({{0.f, LINE_Y, X0}, {0.f, LINE_Y, X1}}, 48.f, 48.f, in, INCONEL);
        for (int b = 0; b < 2; b++) {
            const float sx = b == 0 ? -1.f : 1.f;
            vec3 tip{sx * TIP_X, TIP_Y, MUF_Z + 150.f};
            int run = pipe({{0.f, LINE_Y, X1}, {sx * 70.f, LINE_Y, X1 + 110.f}, {sx * TIP_X, LINE_Y - 10.f, MUF_Z - 200.f}, {tip.x, tip.y, tip.z - 40.f}},
                           38.f, 38.f, {x}, INCONEL);
            pipe({{tip.x, tip.y, tip.z - 45.f}, {tip.x, tip.y, tip.z + 30.f}}, 55.f, 57.f, {run}, BLUED, true);
            L.pipes.back().metal = 0.95f; L.pipes.back().rough = 0.25f;
            L.outlets.push_back({{tip.x, tip.y, tip.z + 30.f}, {0.f, 0.f, 1.f}, 53.f});
        }
    } else {
        std::vector<int> mids;
        for (int b = 0; b < 2; b++) {
            const float sx = b == 0 ? -1.f : 1.f;
            float z0 = zHi + 70.f + 285.f;
            mids.push_back(pipe({{sx * 230.f, LINE_Y, z0}, {sx * 230.f, LINE_Y, z0 + 200.f}, {sx * 200.f, LINE_Y - 10.f, MUF_Z - 160.f},
                                 {sx * 170.f, MUF_Y, MUF_Z - 95.f}}, 35.f, 35.f, {cats[b]}, INCONEL));
        }
        // the rear silencer, across the car
        int muf = pipe({{-280.f, MUF_Y, MUF_Z}, {280.f, MUF_Y, MUF_Z}}, 95.f, 95.f, mids, INCONEL, true);
        // two big round tailpipes, side by side in the middle of the rear
        for (int b = 0; b < 2; b++) {
            const float sx = b == 0 ? -1.f : 1.f;
            vec3 a{sx * TIP_X, TIP_Y, MUF_Z + 80.f}, c{sx * TIP_X, TIP_Y, MUF_Z + 190.f};
            int link = pipe({a, c}, 34.f, 34.f, {muf}, INCONEL);
            pipe({{c.x, c.y, c.z - 5.f}, {c.x, c.y, c.z + 40.f}}, 50.f, 50.f, {link}, TIP, true);
            L.outlets.push_back({{c.x, c.y, c.z + 40.f}, {0.f, 0.f, 1.f}, 46.f});
        }
        L.flap.on = true;
        L.flap.at = {-230.f, LINE_Y, zHi + 70.f + 400.f};
        L.flap.axis = {0.f, 0.f, 1.f};
        L.flap.shaft = {-1.f, 0.f, 0.f};
        L.flap.pipeR = 35.f;
    }

    // intake: a carbon plenum over each bank's runners in the V, the runners into the valley-side
    // ports, one inlet duct from the front of each plenum to an air filter box ahead of the engine
    const float TANK_Y0 = -450.f, TANK_Y1 = -350.f;
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? 1.f : -1.f;   // bank A's runners come from the +x plenum (they cross)
        L.boxes.push_back({{sx > 0.f ? 5.f : -105.f, TANK_Y0, zLo - 70.f}, {sx > 0.f ? 105.f : -5.f, TANK_Y1, zHi + 70.f}, CARBON, 0.5f, 0.2f});
    }
    for (int c = 0; c < N; c++) {
        const float sx = e.cyls[c].bank < 0.f ? 1.f : -1.f;  // the valley side of this head (local x)
        vec3 port = cylPoint(e, c, sx * (0.5f * BORE + 4.f), DECK - 50.f);
        vec3 top{-sx * 55.f, TANK_Y1 + 5.f, e.cyls[c].zCentre};
        vec3 mid = (port + top) * 0.5f;
        int r = pipe({top, mid, port}, 22.f, 21.f, {}, BLACK);
        L.pipes[r].rough = 0.5f; L.pipes[r].metal = 0.4f;
    }
    for (int b = 0; b < 2; b++) {
        const float sx = b == 0 ? 1.f : -1.f;
        const float ym = 0.5f * (TANK_Y0 + TANK_Y1);
        int duct = pipe({{sx * 55.f, ym, zLo - 68.f}, {sx * 55.f, ym, zLo - 180.f}, {sx * 80.f, -330.f, zLo - 280.f}}, 45.f, 45.f, {}, CARBON);
        L.pipes[duct].rough = 0.5f; L.pipes[duct].metal = 0.2f;
    }
    L.boxes.push_back({{-170.f, -420.f, zLo - 420.f}, {170.f, -240.f, zLo - 280.f}, BLACK, 0.85f, 0.f});
    return L;
}
exhaustLayout ferrariLaferrariExhaust(const engineModel &e) { return ferrariLaferrariExhaustWith(e, false); }
exhaustLayout ferrariLaferrariStraightExhaust(const engineModel &e) { return ferrariLaferrariExhaustWith(e, true); }

const engineType &ferrariLaferrariTunedType();  // --tuned yes, below

const engineType &ferrariLaferrariType() {
    static const engineType T = [] {
        engineType t;
        t.id = "laferrari";
        t.aliases = "ferrari ferrari-laferrari la-ferrari v12 f140fe f140";
        t.name = "Ferrari LaFerrari";
        t.summary = "Ferrari LaFerrari F140FE 65 deg V12, 6262 cc, 9250 rpm, 7-speed dual clutch, rear-wheel drive (V12 only, no HY-KERS)";
        t.label = "Ferrari LaFerrari F140FE V12, 6262 cc";
        t.firingLabel = "1-7-5-11-3-9-6-12-2-8-4-10";
        t.windowTitle = "Ferrari LaFerrari F140FE V12";
        t.credit = "LaFerrari V12 built from \"Inline-4 Engine\" by rafaelaraujo55, CC-BY-4.0";
        t.meshFile = "engines/ferrari_laferrari/laferrari.mesh";
        t.buildHint = "python3 -I engines/ferrari_laferrari/build_laferrari.py";
        t.bike = false;
        t.engine = ferrariLaferrariParams;
        t.drive = ferrariLaferrariDriveParams;
        t.physTest = physicsTestCar;
        t.car = ferrariLaferrariCar;
        t.exhaust = ferrariLaferrariExhaust;
        t.hudFiringLine = true;
        t.variants = {{"tuned", ferrariLaferrariTunedType}};
        return t;
    }();
    return T;
}

// ---- --tuned yes: straight-pipe exhaust and an ECU tune ----------------------------------------------
// What a typical straight-pipe LaFerrari would be (estimates, not one tuner's car); the engine keeps
// its 94 x 75.2 mm, 6262 cc, 13.5:1 and its internals:
//   - straight pipes: the catalysts, the silencer and the bypass valve out, the banks crossed in an
//     X-pipe, two straight Inconel pipes to the two tips. Less back pressure, so the top end breathes;
//   - an ECU map: a little more advance at the top, the limiter from 9250 to 9500 rpm (the FXX K's
//     version of the engine makes 860 CV at 9200);
//   - a gearbox map: full-throttle changes at ~9300 rpm. Ratios stay stock.
engineParams ferrariLaferrariTunedParams() {
    engineParams P = ferrariLaferrariParams();
    P.revLimit = 9500.0; P.revResume = 9200.0;
    P.pExhaust = 102500.0;          // no catalysts or silencer: almost no back pressure
    P.veRpm += 300.0;               // breathes best higher up; refitted on the dyno
    P.vePeak += 0.015;
    P.sparkHigh = 33.0;
    // straight pipe: no silencer and no valve, so it is always "open", rings harder, louder, more crackle
    soundParams &S = P.sound;
    S.flapOpenRpm = -1e6; S.flapShutGain = 1.0;  // nothing to shut
    S.pipeLength = 2.2;
    S.pipeReflect = 0.68; S.pipeDampHz = 5000.0;
    S.pipeLowHz = 4400.0;
    S.masterHz = 16000.0;
    S.radiateHz = 350.0;
    S.drive = 0.11;
    S.burble = 1.5;
    S.popRpm = 2500.0; S.popChance = 0.9;
    S.intakeGain = 1.1;
    return P;
}

drivetrainParams ferrariLaferrariTunedDriveParams() {
    drivetrainParams P = ferrariLaferrariDriveParams();
    P.upPedal = 6800.0;             // full pedal: change up at 9300, just under the 9500 limiter
    P.sportUp = 9300.0;
    P.downMax = 8900.0; P.kickMax = 8800.0;
    return P;
}

carSpec ferrariLaferrariTunedCar() {
    carSpec S = ferrariLaferrariCar();
    S.name = "Ferrari LaFerrari F140FE V12 (straight pipe)";
    S.sweepTo = 9500;
    S.torqueWhat = "peak torque (straight pipe)"; S.torqueLo = 685; S.torqueHi = 740;
    S.torqueRpmLo = 6000; S.torqueRpmHi = 8000;
    S.powerWhat = "peak power (straight pipe, ~610 kW)"; S.powerLo = 595; S.powerHi = 635;
    S.powerRpmLo = 8750; S.powerRpmHi = 9500;
    S.torqueAt = {{4000, 550, 690}, {5000, 600, 710}, {9000, 600, 690}};
    S.powerAt = {{9000, 570, 635}, {9500, 555, 635}};
    S.carWhat = "1660 kg with driver, 7-speed dual clutch (tuned), rear-wheel drive, straight pipe, V12 only";
    S.zeroTo100What = "0-100 km/h, no launch control (straight pipe)"; S.zeroTo100Lo = 2.3; S.zeroTo100Hi = 3.7;
    S.launchTo100What = "0-100 km/h, launch control (straight pipe; no grip limit)"; S.launchTo100Lo = 2.2; S.launchTo100Hi = 3.4;
    S.zeroTo200What = "0-200 km/h (straight pipe)"; S.zeroTo200Lo = 5.8; S.zeroTo200Hi = 9.2;
    S.wotUpLo = 8900;
    return S;
}

const engineType &ferrariLaferrariTunedType() {
    static const engineType T = [] {
        engineType t = ferrariLaferrariType();
        t.id = "laferrari-tuned";
        t.name = "Ferrari LaFerrari (straight pipe)";
        t.summary = "Ferrari LaFerrari F140FE V12, straight-pipe build: no cats or silencer, X-pipe, ECU tune, 9500 limiter";
        t.label = "Ferrari LaFerrari F140FE V12, 6262 cc, STRAIGHT PIPE";
        t.windowTitle = "Ferrari LaFerrari F140FE V12 (straight pipe)";
        t.hudTag = "STRAIGHT PIPE";
        t.engine = ferrariLaferrariTunedParams;
        t.drive = ferrariLaferrariTunedDriveParams;
        t.car = ferrariLaferrariTunedCar;
        t.exhaust = ferrariLaferrariStraightExhaust;
        t.variants.clear();  // a variant has no variants of its own
        return t;
    }();
    return T;
}

REGISTER_ENGINE(ferrariLaferrariType, 13);
