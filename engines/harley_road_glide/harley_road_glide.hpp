// 2023 Harley-Davidson Road Glide (FLTRX): the Milwaukee-Eight 114, a 1868 cc 45 deg air/oil-cooled
// pushrod V-twin with both rods on one crankpin, in a touring bike with a frame-mounted fairing, a
// six-speed Cruise Drive box and a belt final drive. Mesh: build_road_glide.py.
//
// Harley-Davidson's 2023 Road Glide spec sheet: 102 x 114.3 mm, 1868 cc, 10.5:1, 165 N m (122 lb ft)
// at 3250 rpm, 69 kW (93 hp) at 5020 rpm; primary chain 34/46 (1.353), gears 3.34 2.31 1.72 1.39 1.18
// 1.00, belt 32/66 (2.063), a 180/55B18 rear tyre, 387 kg in running order. The firing order is the
// common pin's: the rear cylinder fires 315 deg after the front, the front 405 deg after the rear.
// Not published, and chosen here: the rod length, the cam timing, the limiter (~5600 rpm), the
// flywheel's inertia, the gearbox's tooth counts and the aero.
#pragma once
#include "../../src/engine_type.hpp"
#include "../../src/presets.hpp"

// ---- engine: physics and sound (src/physics.hpp engineParams; SI units, angles in rad) ---------
engineParams roadGlideParams() {
    engineParams P = superbikeBaseParams();  // the bike rules (twist grip, spark map shape); a big twin's values follow
    P.bore = 0.102;                 // must match BORE in build_road_glide.py (the stroke comes from the mesh)
    P.compression = 10.5;
    P.ivc = 222.0 * DEGR;           // a torque cam: intake shuts ~42 deg after BDC
    P.evo = 500.0 * DEGR;           // exhaust opens 40 deg before BDC
    P.blowdown = 16.0 * DEGR;       // a big cylinder takes longer to empty
    P.burn = 56.0 * DEGR;           // a 102 mm bore, one plug: a slow burn
    P.residualMin = 0.62;
    P.cycleCovIdle = 0.045;         // a big twin's idle: every firing a little different
    P.mRecip = 0.95;                // kg: 102 mm piston, pin, rings, 1/3 of the rod
    P.inertia = 0.100;              // kg m^2: the two flywheel discs, the alternator rotor, the primary sprocket
    P.vManifold = 1.1e-3;           // m^3: the air cleaner's backplate and the manifold
    P.throttleArea = 2.38e-3;       // m^2: one 55 mm throttle body for both cylinders
    // the idle valve, scaled from the superbike preset's 1000 cc four at 1250 rpm to 1868 cc at 900
    P.idleBase = 2.2e-5; P.idleMin = 1.4e-5; P.idleMax = 1.4e-4;
    P.idleRpm = 900.0;
    P.idleBand = 250.0;
    P.starterTorque = 260.0;        // N m at the crank: 1868 cc at 10.5:1 (compression release helps)
    P.starterMaxRpm = 450.0;
    P.revLimit = 5600.0; P.revResume = 5400.0;
    P.fmepA = 0.95e5; P.fmepB = 0.12e5; P.fmepC = 0.03e5;  // pushrods, a long stroke, the oil pump
    P.pedalRate = 6.0;              // twist grip, heavier springs than a superbike's
    // VE: tuned to the published 165 N m at 3250 and 69 kW at 5020
    P.veBase = 0.38; P.vePeak = 0.53; P.veRpm = 3300.0; P.veWidth = 3400.0;
    // pressure-wave tuning (estimates): the air cleaner, 55 mm throttle body, the Y manifold and the
    // ports, ~0.36 m, ram at ~3500 rpm; the headers to the crossover under the gearbox
    P.ramLen = 0.36; P.ramDia = 0.052; P.ramGain = 0.02;
    P.scavGain = 0.03;
    P.sparkLow = 10.0; P.sparkHigh = 32.0; P.sparkFrom = 900.0; P.sparkSpan = 3000.0;
    P.mapMin = 30e3;
    P.rpmScale = 6000.0;
    P.fuelCutRpm = 1600.0;
    // the flywheels carry about half the reciprocating mass (the counterbalancer is not modelled)
    P.counterweight = 0.5;
    // the powertrain (engine and gearbox, ~120 kg) on the touring frame's rubber mounts: soft, so the
    // famous shake at idle
    P.blockMass = 120.0; P.blockRollInertia = 3.0;
    P.mountFreqY = 9.0; P.mountFreqRoll = 7.0;
    // the voice: the uneven 315-405 firing comes from the physics; the settings give it the big, low
    // potato-potato through long headers, the crossover and the two catalyst mufflers
    P.sound = soundParams();
    soundParams &S = P.sound;
    S.detailed = true;
    S.pipeLength = 2.0;             // header, crossover, muffler
    S.pipeLowHz = 1100.0; S.pipeResHz = 85.0; S.pipeResGain = 0.8;
    S.flapOpenRpm = 1e9;            // no exhaust valve
    S.flapShutHz = 1400.0; S.flapShutGain = 0.75;
    S.masterHz = 7000.0;
    S.airboxHz = 110.0; S.intakeHowlHz = 420.0; S.intakeGain = 0.5;  // the air cleaner on the right
    S.popRpm = 2200.0; S.popChance = 0.12;
    // nearly all of a big twin's sound is under 150 Hz: as on the MX King, the burble is kept down so
    // its peaks leave room for the gain, and the radiated bark carries the note. The loudest moment is
    // the big blip in neutral (peak ~0.57); full throttle comes out ~7 dB(A) under the superbikes', as a
    // stock touring bike's mufflers should
    S.radiateHz = 90.0;
    S.burble = 1.5;
    S.tick = 0.45; S.tickHz = 1800.0;  // pushrods and rockers, hydraulic lifters: a soft clatter
    S.drive = 0.11;                 // set from the --wav level line
    return P;
}

// ---- drivetrain: the Cruise Drive six-speed, belt final drive, the Road Glide -----------------------
drivetrainParams roadGlideDriveParams() {
    drivetrainParams P = superbikeDriveBase();  // the bike drivetrain; a touring bike's numbers below
    P.gears = 6;
    P.primary = 46.0 / 34.0;                    // primary chain, 1.353
    P.primaryIn = 34; P.primaryOut = 46;
    P.teethIn = {0, 12, 16, 18, 23, 22, 28};    // 3.33 2.31 1.72 1.39 1.18 1.00 (tooth counts chosen to fit the ratios)
    P.teethOut = {0, 40, 37, 31, 32, 26, 28};
    ratiosFromTeeth(P);
    P.finalDrive = 66.0 / 32.0;                 // belt, 2.063
    P.sprocketTeeth = 32;
    P.wheelRadius = 0.325;                      // 180/55B18, loaded
    P.carMass = 467.0;                          // 387 kg in running order and an 80 kg rider
    P.cdA = 0.70;                               // the fairing, the bags and an upright rider
    P.crr = 0.020;
    P.wheelInertia = 2.4;                       // 18 in and 19 in cast wheels, big discs, wide tyres
    P.inputInertia = 0.012;                     // a big clutch basket and the gearbox shafts
    P.clutchCapacity = 420.0;                   // N m at the crank: 2.5 x the peak, for the big twin's firing pulses
    P.slipper = 0.5;                            // assist-and-slip clutch
    P.wheelieAccel = 0.0;                       // no wheelie control
    P.brakeDecel = 8.0;
    // the automatic: take-off and shift points for a 5600 rpm twin that pulls from 1500
    P.openRpm = 1100.0; P.idleOpenRpm = 1200.0; P.biteSpan = 900.0;
    P.launchPedal = 1300.0;
    P.upBase = 2000.0; P.upPedal = 2800.0;      // 4800 rpm at full throttle, past the power peak
    P.upMargin = 300.0;
    P.normalDown = 1500.0;
    P.sportUp = 5400.0; P.sportDown = 3800.0;
    P.downMax = 5000.0; P.kickRpm = 3500.0; P.kickMax = 5000.0; P.loadDownMax = 4200.0;
    P.pickRpm = 3000.0; P.pickMax = 5000.0;
    P.qsMaxRpm = 5500.0;
    P.qsMatchTimeout = 0.45;                    // the heavy flywheels take a while to blip up
    P.clutchReleaseRate = 0.3;                  // the rider eases the heavy bike away on the lever
    return P;
}

// ---- --phystest targets (src/engine_type.hpp bikeSpec) -----------------------------------------
bikeSpec roadGlideSpec() {
    bikeSpec S{};
    S.name = "Harley-Davidson Road Glide (M8 114)";
    S.dispLo = 1860; S.dispHi = 1876;           // cc: 1868 quoted
    S.limLo = 5600; S.limHi = 5900;
    S.torqueWhat = "peak torque (H-D: 165 N m)"; S.torqueLo = 157; S.torqueHi = 173;
    S.torqueRpmWhat = "peak torque rpm (H-D: 3250)"; S.torqueRpmLo = 3000; S.torqueRpmHi = 4000;
    S.powerWhat = "peak power (H-D: 69 kW / 93 hp)"; S.powerLo = 65.5; S.powerHi = 72.5;
    S.powerRpmWhat = "peak power rpm (H-D: 5020)"; S.powerRpmLo = 4500; S.powerRpmHi = 5500;
    S.sweepTo = 5500;
    S.pattern = {315.0, 405.0};                 // front, rear 315 deg later, front 405 deg after that
    S.patternWhat = "45 deg V-twin 315-405 (max error)";
    S.bikeWhat = "Road Glide gearing, 467 kg with rider";
    S.upshiftLo = 4600; S.upshiftHi = 5300;
    S.topWhat = "top speed after 30 s (tests ~175-190 km/h)"; S.topLo = 165; S.topHi = 200;
    S.neutralSettle = 4.0;                      // the heavy flywheels take a while to fall back to idle
    // a big touring twin, not a superbike
    S.crankLo = 180; S.crankHi = 450;
    S.catchRpm = 650;
    S.flareLo = 1000; S.flareHi = 2600;
    S.idleLo = 820; S.idleHi = 1000;
    S.idleMapLo = 25; S.idleMapHi = 65;
    S.idleGearLo = 780; S.idleGearHi = 1100;
    S.closedLo = 780; S.closedHi = 1300;
    S.toLimiterLo = 0.25; S.toLimiterHi = 2.5;
    S.coastFromRpm = 5000;
    S.shakeRpm = 4000;
    S.shakeMax1st = 7500;                       // N: a twin with half its reciprocating mass balanced
    S.firingRpm = 2000;
    S.zeroTo100What = "0-100 km/h (tests ~4.5-5.5 s)"; S.zeroTo100Lo = 4.0; S.zeroTo100Hi = 6.0;
    S.zeroTo200What = nullptr;                  // it never gets there
    S.launchAccelLo = 0.35; S.launchAccelHi = 0.9;
    S.shiftRpm = 5000; S.shiftRpmGentle = 4200;
    S.neutralRevMin = 3500;
    S.neutralIdleLo = 700; S.neutralIdleHi = 1700;
    S.rejoinLo = 1200; S.rejoinHi = 5700;
    S.takeoffMinRpm = 450;                      // a big twin lugs down on the gentle take-off
    S.liftsFront = false;
    S.downshiftMaxMs = 500;
    return S;
}

// ---- exhaust (src/exhaust.hpp): the touring 2-1-2 --------------------------------------------------
// Both headers on the right (-z, the side opposite the primary): the front one forward out of its head
// and down in front of the crankcase, the rear one back out of its head and down behind the barrel.
// They meet in the crossover under the gearbox, which feeds a link and a muffler (the catalyst is in
// it) on each side, low under the saddlebags with their tapered end caps. Mesh space: front +x, "up" -y.
exhaustLayout roadGlideExhaust(const engineModel &e) {
    exhaustLayout L;
    const std::array<float, 4> CHROME{0.80f, 0.80f, 0.82f, 1.f}, SHIELD{0.70f, 0.70f, 0.72f, 1.f},
        BLACK{0.08f, 0.08f, 0.09f, 1.f};
    auto pipe = [&](std::vector<vec3> pts, float r0, float r1, int cyl, std::vector<int> from, std::array<float, 4> rgba,
                    bool capStart = false, bool capEnd = false) {
        pipeSpec p;
        p.pts = pts; p.r0 = r0; p.r1 = r1; p.cyl = cyl; p.from = from; p.rgba = rgba;
        p.rough = rgba == BLACK ? 0.5f : 0.12f;
        p.metal = rgba == BLACK ? 0.3f : 1.f;
        p.capStart = capStart; p.capEnd = capEnd;
        L.pipes.push_back(p);
        return static_cast<int>(L.pipes.size()) - 1;
    };
    // ports: the front head's front face (local +x), the rear head's back face (local -x), mid-head
    auto port = [&](int c, float side) { return cylPoint(e, c, side * (0.5f * e.cyls[c].bore + 22.f), e.cyls[c].deckY - 42.f); };
    auto out = [&](int c, float side) { return port(c, side) + cylDir(e, c, side, 0.3f) * 45.f; };
    int front = pipe({port(0, 1.f), out(0, 1.f), {262.f, -205.f, -50.f}, {270.f, -60.f, -100.f}, {235.f, 90.f, -122.f},
                      {150.f, 180.f, -128.f}, {30.f, 196.f, -128.f}, {-80.f, 198.f, -126.f}}, 22.f, 23.f, 0, {}, CHROME);
    int rear = pipe({port(1, -1.f), out(1, -1.f), {-262.f, -230.f, -40.f}, {-268.f, -120.f, -105.f}, {-215.f, 20.f, -128.f},
                     {-150.f, 140.f, -132.f}, {-110.f, 185.f, -130.f}, {-90.f, 197.f, -127.f}}, 22.f, 23.f, 1, {}, CHROME);
    // the crossover: both headers in, a link out to each muffler
    int cross = pipe({{-85.f, 198.f, -126.f}, {-150.f, 202.f, -110.f}, {-230.f, 205.f, -60.f}}, 32.f, 34.f, -1, {front, rear},
                     BLACK);
    int right = pipe({{-225.f, 205.f, -70.f}, {-300.f, 195.f, -150.f}, {-400.f, 170.f, -200.f}, {-470.f, 150.f, -212.f}}, 27.f,
                     27.f, -1, {cross}, CHROME);
    int left = pipe({{-230.f, 205.f, -55.f}, {-300.f, 212.f, 30.f}, {-380.f, 190.f, 160.f}, {-470.f, 150.f, 212.f}}, 27.f, 27.f,
                    -1, {cross}, CHROME);
    for (auto [link, side] : {std::pair{right, -1.f}, std::pair{left, 1.f}}) {
        // the muffler (the catalyst inside it), a chrome tapered can, and its black end cap
        int can = pipe({{-460.f, 152.f, side * 214.f}, {-1080.f, 108.f, side * 222.f}}, 50.f, 46.f, -1, {link}, CHROME, true,
                       true);
        L.pipes[can].acoustic = pipeAcoustic::silencer;  // the catalyst sits inside it
        int cap = pipe({{-1075.f, 108.f, side * 222.f}, {-1110.f, 106.f, side * 223.f}}, 46.f, 38.f, -1, {can}, BLACK, true);
        pipe({{-1108.f, 106.f, side * 223.f}, {-1122.f, 105.f, side * 223.f}}, 24.f, 24.f, -1, {cap}, SHIELD, true);
        L.outlets.push_back({{-1122.f, 105.f, side * 223.f}, {-1.f, -0.03f, 0.f}, 24.f});
    }
    return L;
}

const engineType &roadGlideTunedType();  // --tuned yes, below

// ---- the engine type -------------------------------------------------------------------------------
const engineType &roadGlideType() {
    static const engineType T = [] {
        engineType t;
        t.id = "road-glide";
        t.aliases = "roadglide road_glide harley harley-davidson hd fltrx m8 m8-114 milwaukee-eight milwaukee-eight-114 "
                    "vtwin v-twin";
        t.name = "Harley-Davidson Road Glide";
        t.summary = "2023 Harley-Davidson Road Glide: Milwaukee-Eight 114, 1868 cc 45 deg V-twin, 6-speed, belt drive";
        t.label = "Harley-Davidson Milwaukee-Eight 114, 1868 cc 45 deg V-twin";
        t.firingLabel = "45 deg V-twin, 315-405";
        t.windowTitle = "Harley-Davidson Road Glide";
        t.credit = "built from \"Inline-4 Engine\" by rafaelaraujo55, CC-BY-4.0";
        t.meshFile = "engines/harley_road_glide/road_glide.mesh";
        t.buildHint = "python3 -I engines/harley_road_glide/build_road_glide.py";
        t.bike = true;
        t.engine = roadGlideParams;
        t.drive = roadGlideDriveParams;
        t.physTest = physicsTestBike;
        t.spec = roadGlideSpec;
        t.exhaust = roadGlideExhaust;
        t.gearboxSide = -1.f;               // the crank turns forward, front at +x: the box sits behind, toward -x
        t.primaryModule = 2.6f * 84.f / (34.f + 46.f);
        // --wav: the start-up and the potato-potato idle, blips, then a pull through the gears and back
        t.ride = {
            {1.2, true, 0.0, 0, "starter"},          {4.5, false, 0.0, 0, "idle (potato-potato)"},
            {4.8, false, 0.4, 0, "blip"},            {6.3, false, 0.0, 0, "idle"},
            {6.7, false, 0.8, 0, "big blip"},        {8.5, false, 0.0, 0, "falling back"},
            {9.0, false, 0.0, 1, "into 1st"},        {22.0, false, 1.0, 0, "full throttle up the box"},
            {23.0, false, 0.0, 0, "rolling off, engine braking"},
            {24.0, false, 0.0, -1, "down a gear", true},
            {25.0, false, 0.0, -1, "down a gear", true},
            {27.0, false, 0.0, 0, "brakes off, overrun", false},
            {31.0, false, 0.45, 0, "cruising", false},
        };
        t.variants = {{"tuned", roadGlideTunedType}};
        return t;
    }();
    return T;
}

// ---- --tuned yes: Screamin' Eagle 131 and straight drag pipes ------------------------------------
// The usual big build for a Milwaukee-Eight touring bike: Harley's own Screamin' Eagle Milwaukee-Eight
// 131 crate engine (109.5 x 114.3 mm, 2147 cc quoted, CNC-ported heads, a hotter cam, 10.7:1), quoted
// at about 121 hp (90 kW) and 141 lb ft (191 N m), with the Screamin' Eagle heavy-breather air
// cleaner, a 64 mm throttle body and a Pro Street Tuner map, and a pair of straight 2-into-2 drag pipes
// in place of the 2-1-2 (estimates for those: no mufflers, no catalysts, no crossover). The map lifts
// the limiter to 6000 rpm. The rest of the bike is stock.
engineParams roadGlideTunedParams() {
    engineParams P = roadGlideParams();
    P.bore = 0.1095;                // must match BORE_131 in build_road_glide.py
    P.compression = 10.7;
    P.ivc = 232.0 * DEGR;           // the hotter cam: intake shuts ~52 deg after BDC
    P.evo = 490.0 * DEGR;           // exhaust opens 50 deg before BDC
    P.residualMin = 0.55;           // more overlap: a choppier idle
    P.cycleCovIdle = 0.06;
    P.mRecip = 1.05;                // the bigger forged piston
    P.vManifold = 1.2e-3;
    P.throttleArea = 3.22e-3;       // 64 mm throttle body
    P.idleBase = 2.6e-5; P.idleMin = 1.7e-5; P.idleMax = 1.7e-4;
    P.idleRpm = 950.0;
    P.starterTorque = 300.0;        // more to push over at 10.7:1
    P.revLimit = 6000.0; P.revResume = 5800.0;
    // VE: tuned to ~191 N m and ~90 kW
    P.veBase = 0.36; P.vePeak = 0.54; P.veRpm = 3800.0; P.veWidth = 3900.0;
    P.ramLen = 0.32; P.ramDia = 0.060;
    P.sparkHigh = 33.0;
    P.rpmScale = 7000.0;
    soundParams &S = P.sound;       // straight drag pipes: loud, open and crackly on the overrun
    S.pipeLength = 0.95;            // each cylinder's own straight pipe
    S.pipeLowHz = 2000.0; S.pipeResHz = 140.0; S.pipeResGain = 1.2;
    S.flapShutHz = 3500.0; S.flapShutGain = 1.0;
    S.intakeGain = 0.9;             // the heavy breather's open filter
    S.popRpm = 1800.0; S.popChance = 0.45;
    // brighter than stock: more of the radiated bark and the open pipes' flow rasp, about 2 dB(A) over
    // stock at full throttle with the big blip's peak at ~0.69
    S.radiateHz = 70.0;
    S.burble = 1.5;
    S.raspGain = 1.5;
    S.drive = 0.039;
    return P;
}

drivetrainParams roadGlideTunedDriveParams() {
    drivetrainParams P = roadGlideDriveParams();
    P.clutchCapacity = 500.0;       // heavier clutch springs for the torque
    P.upPedal = 3200.0;             // full throttle: change up at ~5200, past the power peak
    P.sportUp = 5800.0;
    P.qsMaxRpm = 5900.0;
    return P;
}

bikeSpec roadGlideTunedSpec() {
    bikeSpec S = roadGlideSpec();
    S.name = "Harley-Davidson Road Glide, Screamin' Eagle 131";
    S.dispLo = 2140; S.dispHi = 2160;           // cc: 2147 quoted (109.5 x 114.3 mm: 2153)
    S.limLo = 6000; S.limHi = 6300;
    S.torqueWhat = "peak torque (SE 131: ~191 N m)"; S.torqueLo = 182; S.torqueHi = 202;
    S.torqueRpmWhat = "peak torque rpm (SE 131)"; S.torqueRpmLo = 3000; S.torqueRpmHi = 4000;
    S.powerWhat = "peak power (SE 131: ~90 kW / 121 hp)"; S.powerLo = 85; S.powerHi = 96;
    S.powerRpmWhat = "peak power rpm (SE 131)"; S.powerRpmLo = 5000; S.powerRpmHi = 6000;
    S.sweepTo = 6000;
    S.bikeWhat = "Road Glide gearing, 467 kg with rider (SE 131, drag pipes)";
    S.upshiftLo = 5000; S.upshiftHi = 5600;
    S.launchAccelHi = 1.0;                      // the bigger engine pulls harder off the line
    S.topWhat = "top speed after 30 s (SE 131, estimate)"; S.topLo = 180; S.topHi = 215;
    S.idleLo = 860; S.idleHi = 1050;
    S.idleGearLo = 800; S.idleGearHi = 1150;
    S.zeroTo100What = "0-100 km/h (SE 131, estimate)"; S.zeroTo100Lo = 3.4; S.zeroTo100Hi = 5.2;
    S.shiftRpm = 5400; S.shiftRpmGentle = 4500;
    return S;
}

// straight 2-into-2 drag pipes: two chrome pipes on the right, the front one down in front of the
// crankcase and back under the engine, the rear one down behind the barrel, stacked one over the other
// and ending behind the floorboard, open
exhaustLayout roadGlideTunedExhaust(const engineModel &e) {
    exhaustLayout L;
    const std::array<float, 4> CHROME{0.80f, 0.80f, 0.82f, 1.f}, BLACK{0.08f, 0.08f, 0.09f, 1.f};
    auto pipe = [&](std::vector<vec3> pts, float r0, float r1, int cyl, std::vector<int> from, std::array<float, 4> rgba,
                    bool capStart = false) {
        pipeSpec p;
        p.pts = pts; p.r0 = r0; p.r1 = r1; p.cyl = cyl; p.from = from; p.rgba = rgba;
        p.rough = rgba == BLACK ? 0.5f : 0.12f;
        p.metal = rgba == BLACK ? 0.3f : 1.f;
        p.capStart = capStart;
        L.pipes.push_back(p);
        return static_cast<int>(L.pipes.size()) - 1;
    };
    auto port = [&](int c, float side) { return cylPoint(e, c, side * (0.5f * e.cyls[c].bore + 22.f), e.cyls[c].deckY - 42.f); };
    auto out = [&](int c, float side) { return port(c, side) + cylDir(e, c, side, 0.3f) * 45.f; };
    pipe({port(0, 1.f), out(0, 1.f), {270.f, -205.f, -55.f}, {280.f, -60.f, -110.f}, {245.f, 80.f, -140.f},
                      {150.f, 150.f, -150.f}, {0.f, 150.f, -150.f}, {-250.f, 140.f, -160.f}, {-640.f, 110.f, -175.f}},
                     23.f, 24.f, 0, {}, CHROME);
    pipe({port(1, -1.f), out(1, -1.f), {-262.f, -230.f, -45.f}, {-270.f, -120.f, -115.f}, {-240.f, 10.f, -150.f},
                     {-280.f, 75.f, -165.f}, {-620.f, 55.f, -180.f}}, 23.f, 24.f, 1, {}, CHROME);
    // black clamps near each tip, then the open ends
    for (vec3 at : {vec3{-600.f, 113.f, -174.f}, vec3{-585.f, 57.f, -179.f}})
        L.boxes.push_back({at - vec3{8.f, 27.f, 27.f}, at + vec3{8.f, 27.f, 27.f}, BLACK, 0.5f, 0.3f});
    L.outlets.push_back({{-640.f, 110.f, -175.f}, {-1.f, -0.07f, -0.04f}, 24.f});
    L.outlets.push_back({{-620.f, 55.f, -180.f}, {-1.f, -0.06f, -0.04f}, 24.f});
    return L;
}

const engineType &roadGlideTunedType() {
    static const engineType T = [] {
        engineType t = roadGlideType();
        t.id = "road-glide-tuned";
        t.name = "Harley-Davidson Road Glide, Screamin' Eagle 131";
        t.summary = "Road Glide with the Screamin' Eagle Milwaukee-Eight 131 (2147 cc), heavy breather, 6000 rpm map, straight drag pipes";
        t.label = "Screamin' Eagle Milwaukee-Eight 131, 2147 cc V-twin, TUNED";
        t.windowTitle = "Harley-Davidson Road Glide (SE 131)";
        t.hudTag = "TUNED";
        t.meshFile = "engines/harley_road_glide/road_glide_131.mesh";
        t.engine = roadGlideTunedParams;
        t.drive = roadGlideTunedDriveParams;
        t.spec = roadGlideTunedSpec;
        t.exhaust = roadGlideTunedExhaust;
        t.variants.clear();  // a variant has no variants of its own
        return t;
    }();
    return T;
}

REGISTER_ENGINE(roadGlideType, 52);
