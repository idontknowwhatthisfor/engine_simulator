// Nissan Skyline GT-R (R34, BNR34, 1999-2002): the RB26DETT twin-turbo inline-6, the Getrag 6-speed
// manual and ATTESA E-TS all-wheel drive. Engine, twin turbo, sound, gearing, exhaust, test targets and
// the engine type. Mesh: build_rb26.py -> rb26.mesh (built from the inline-4 model's parts).
#pragma once
#include "../../src/engine_type.hpp"

// Nissan RB26DETT (R34): 2568 cc, 86.0 x 73.7 mm, 8.5:1, cast-iron block, forged crank on seven mains,
// 121.5 mm rods, DOHC 24 valves on solid lifters (cams 240 / 236 deg, 8.58 / 8.28 mm lift), six
// individual throttles off one plenum, firing 1-5-3-6-2-4 every 120 deg. Two parallel T25/T28-type
// turbos with ceramic turbine wheels, cylinders 1-3 driving the front one and 4-6 the rear, both
// blowing into one front-mounted intercooler. Nissan rated it 206 kW (280 PS) at 6800 rpm (the
// Japanese makers' "gentlemen's agreement" cap) and 392 N m (40.0 kgf m) at 4400; stock cars on a dyno
// make about 320 PS at the crank, so the simulator sits between the two. Values Nissan does not publish
// (inertia, friction, cam timing, turbo map) are estimates.
//
// The physics has one turbo (src/physics.hpp turboParams): here it stands for the pair. Two equal
// turbos on equal manifolds run at the same shaft speed and boost, so the pair is one turbo with twice
// the flow (map flow, turbine nozzle, wastegate) and twice the rotating inertia, driven by twice the
// exhaust: it spools like one of the small turbos, which is why Nissan fitted two. The exhaust layout
// draws both (exhaustLayout::turbo2), spinning at that shaft speed.
engineParams nissanRb26Params() {
    engineParams P;                 // a car: the generic baseline, then the RB26's own values
    P.bore = 0.086;
    P.compression = 8.5;
    P.ivc = 237.0 * DEGR;           // 240 deg intake cam: closes ~57 deg after BDC
    P.evo = 485.0 * DEGR;           // 236 deg exhaust cam: opens ~55 deg before BDC
    P.burn = 50.0 * DEGR;           // port injection, pent-roof chamber
    P.mRecip = 0.62;                // piston, pin and 1/3 of the 121.5 mm steel rod
    P.inertia = 0.19;               // forged crank, a single-mass flywheel and the twin-plate clutch
    P.vManifold = 3.2e-3;           // the plenum over the six throttles
    P.throttleArea = 9.5e-3;        // six 45 mm throttle bores
    P.idleBase = 2.6e-5; P.idleMin = 2.0e-5; P.idleMax = 1.6e-4;  // a 2.6 L's worth of idle air
    P.idleRpm = 900.0;
    P.starterTorque = 170.0;
    P.starterMaxRpm = 300.0;
    P.revLimit = 8000.0; P.revResume = 7750.0;  // the R34's fuel cut, at the end of the tacho's red line
    P.fmepA = 1.05e5; P.fmepB = 0.13e5; P.fmepC = 0.035e5;  // solid lifters, seven mains
    // calibrated with --engine-type rb26 --phystest, with the boost target below, to Nissan's 392 N m at
    // 4400 rpm and a power peak near 6800
    P.veBase = 0.80; P.vePeak = 0.14; P.veRpm = 5200.0; P.veWidth = 3200.0;
    // pressure-wave tuning (estimates), weak on a turbo engine: ~0.28 m from the plenum through the
    // individual throttles to the valves; the three-into-one manifolds into each turbine reflect at the
    // merge (measured on the drawn layout by setupSim), a trace of scavenging
    P.ramLen = 0.28; P.ramDia = 0.045; P.ramGain = 0.03;
    P.scavGain = 0.01;
    P.sparkLow = 8.0; P.sparkHigh = 30.0; P.sparkFrom = 900.0; P.sparkSpan = 4000.0;
    P.fuelCutRpm = 1500.0;
    P.rpmScale = 9000.0;
    P.counterweight = 0.0;          // an inline-6 is in perfect primary and secondary balance
    P.blockMass = 230.0; P.blockRollInertia = 8.0;  // the iron block
    P.mountFreqY = 11.0; P.mountFreqRoll = 8.5;

    // the pair of turbos as one (see above). Each: a T28-sized compressor and a small ceramic turbine,
    // on full boost from ~3500-4000 rpm. The R34's ECU holds ~0.8 bar to 4500 rpm, then lets it taper to
    // ~0.7 bar at the limiter (the small turbines choke the exhaust at the top end); no torque limit
    turboParams &T = P.turbo;
    T.boostMap = 182e3;             // ~0.8 bar
    T.chargeMax = 0.0;
    T.boostFallRpm = 5000.0; T.boostTopRpm = 8000.0; T.boostTop = 172e3;
    T.inertia = 2 * 2.2e-5;         // two light ceramic turbine wheels and their compressors
    T.maxRpm = 190000.0;
    T.prRef = 2.6; T.rpmRef = 160000.0;
    T.flowPeakRef = 0.08;           // the pair: left of the engine's flow from 2500 rpm (no surge at full throttle)
    T.chokeFall = 0.03;
    T.ductLA = 0.7 / (2 * 1.8e-3);  // two inlet pipes
    T.vCharge = 6.0e-3;             // two compressor outlets, the front-mounted core and the long pipe back
    T.icDrop = 0.9e5;
    T.icEffStill = 0.55; T.icEffMoving = 0.8;
    T.bovArea = 4.5e-4;             // the factory recirculating valve
    T.etaC = 0.70; T.etaT = 0.66;
    T.turbineArea = 2 * 0.24e-3;
    T.wastegateArea = 2 * 1.8e-3;   // an internal wastegate in each turbine housing
    T.vExhaust = 2.4e-3;
    T.bearingLoss = 2 * 0.8e-6;
    T.knockRetard = 5.0;            // the low 8.5:1 leaves room for the boost
    T.tExhLight = 850.0; T.tExhFull = 1200.0;

    // the voice: a smooth inline-6 (3 x crank pulses per turn, a clean straight-six howl at the top),
    // muffled by the stock catalyst and the big rear silencer, the twin turbos' whistle and the blow-off
    // valve's chatter. The detailed voice's stages (src/sound.hpp) give the radiated howl and the crackle
    P.sound = soundParams();
    soundParams &S = P.sound;
    S.detailed = true;
    S.pipeLength = 3.0;             // manifolds, turbos, front pipe, catalyst, mid pipe and the rear silencer
    S.pipeLowHz = 1900.0; S.pipeResHz = 110.0; S.pipeResGain = 0.7;
    S.pipeReflect = 0.5;
    S.masterHz = 8500.0;
    S.flapOpenRpm = -1e6; S.flapShutGain = 1.0;  // no exhaust flap
    S.airboxHz = 170.0; S.intakeHowlHz = 700.0; S.intakeGain = 0.6;
    S.popRpm = 2500.0; S.popChance = 0.25;
    S.whineGain = 0.0;              // helical gears
    S.drive = 0.45;                 // set from --wav: peak ~0.82, a little louder than the other cars
    S.radiateHz = 160.0;
    S.burble = 2.0;
    S.burbleFadeFrom = 3500.0; S.burbleFadeSpan = 2500.0; S.burbleHigh = 0.4;
    S.tick = 0.2;                   // solid lifters
    S.turboGain = 0.3;              // the turbos' whistle, whoosh and blow-off, well under the engine
    S.raspGain = 0.3;               // the turbulent exhaust rasp turned well down: the six's clean howl over the hiss
    return P;
}

// Getrag 233 6-speed manual (BNR34): 3.827 2.360 1.685 1.312 1.000 0.793, reverse 3.280, final drive
// 3.545. 245/40 ZR18 tyres (0.327 m), 1560 kg plus a 75 kg driver, ATTESA E-TS all-wheel drive (the
// simulator has no grip limit), Cd ~0.35 on ~1.95 m^2 (estimate). Driven by the simulator's automatic
// clutch and shift like every car, with a manual's slower changes. Nissan's 180 km/h speed limiter
// (Japanese market) is not fitted
drivetrainParams nissanRb26DriveParams() {
    drivetrainParams P;
    P.ratios = {0.0, 3.827, 2.360, 1.685, 1.312, 1.000, 0.793};
    P.gears = 6;
    P.reverseRatio = 3.280;
    P.finalDrive = 3.545;
    P.wheelRadius = 0.327;
    P.carMass = 1635.0;
    P.wheelInertia = 4.8;           // four 18 in wheels, Brembo discs, the transfer case and front shafts
    P.efficiency = 0.86;            // a manual box with all-wheel drive
    P.cdA = 0.68;
    P.crr = 0.012;
    P.clutchCapacity = 620.0;       // the push-type twin-plate clutch
    P.clutchStiffness = 550.0;
    P.inputInertia = 0.035;
    P.brakeDecel = 10.0;
    P.shiftOpen = 0.08; P.shiftClose = 0.22;  // a quick hand on an H-pattern box
    P.dualClutch = false;
    P.normalDown = 1400.0;
    P.sportUp = 7600.0; P.sportDown = 5000.0;
    P.matchHold = 0.4;
    P.openRpm = 1050.0; P.idleOpenRpm = 1150.0; P.biteSpan = 1500.0;
    P.launchPedal = 3000.0;         // no launch control: a held-rpm clutch drop near 4000, on boost
    P.upBase = 2000.0; P.upPedal = 5700.0;  // full pedal: change up at 7700, just under the 8000 limiter
    P.upMargin = 300.0;
    P.downMax = 7000.0; P.kickRpm = 5000.0; P.kickMax = 7000.0; P.loadDownMax = 5500.0;
    P.pickRpm = 2800.0; P.pickMax = 6800.0;
    return P;
}

// --phystest targets (src/test_car.hpp): Nissan's figures and road tests, with tolerance
carSpec nissanRb26Car() {
    carSpec S;
    S.name = "Nissan RB26DETT";
    S.dispLo = 2560; S.dispHi = 2578;
    S.flareLo = 1000; S.flareHi = 2300;
    S.idleLo = 840; S.idleHi = 980;
    S.idleMapLo = 20; S.idleMapHi = 55;
    S.toLimiterLo = 0.5; S.toLimiterHi = 3.0;
    S.liftLo = 750; S.liftHi = 1150;
    S.sweepTo = 8000;
    // Nissan: 392 N m at 4400 rpm; 206 kW (280 PS) at 6800, which stock engines beat (~235 kW on dynos)
    S.torqueWhat = "peak torque (Nissan: 392 N m at 4400)"; S.torqueLo = 375; S.torqueHi = 425;
    S.torqueRpmLo = 3500; S.torqueRpmHi = 5000;
    S.powerWhat = "peak power (Nissan: 206 kW / 280 PS, ~235 kW measured)"; S.powerLo = 206; S.powerHi = 245;
    S.powerRpmLo = 6000; S.powerRpmHi = 7500;
    S.torqueAt = {{3000, 280, 390}, {4500, 370, 425}, {6500, 300, 360}};
    S.powerAt = {{6000, 195, 240}, {7000, 200, 245}, {7500, 185, 240}};
    S.cylMaxLo = 80; S.cylMaxHi = 140;
    S.turboMaxLo = 100; S.turboMaxHi = 190;
    S.boostCheckRpm = 4000;
    S.spoolRpm = 3500; S.spoolLo = 0.3; S.spoolHi = 2.5;
    S.carWhat = "1635 kg with driver, Getrag 6-speed manual, ATTESA E-TS all-wheel drive";
    // road tests: 0-100 km/h 4.7-5.2 s and the quarter mile in ~13.0-13.3 s at ~170 km/h, which puts
    // 0-200 km/h near 17-19 s; the simulator has no grip limit
    S.zeroTo100What = "0-100 km/h (tests: ~4.7-5.2 s)"; S.zeroTo100Lo = 4.2; S.zeroTo100Hi = 5.8;
    S.zeroTo200What = "0-200 km/h (~17-19 s from a ~13 s quarter mile)"; S.zeroTo200Lo = 15.0; S.zeroTo200Hi = 20.0;
    S.launchLo = 2500; S.launchHi = 6500;
    S.wotUpLo = 7300;
    S.lightUpLo = 2000; S.lightUpHi = 3500;
    S.hillPedal = 0.35; S.hillGrade = 0.15; S.flatGearLo = 3; S.flatGearHi = 6;
    S.dumpStalls = true;
    S.reverseLo = -45; S.reverseHi = -5;
    return S;
}

// exhaust and intake, mesh space (mm, "up" is -y, the front of the car at -z, the gearbox at +z).
// The exhaust ports are on the +x side. Cylinders 1-3 gather in a cast three-into-one manifold over
// the front turbo, 4-6 over the rear one; the turbos hang beside the block one behind the other, each
// turned on its shaft so the turbine inlet faces up and in to its manifold, compressor forward. Each
// turbine's outlet elbow (the "dump pipe") drops down and back, the two join under the gearbox into
// one front pipe: a catalyst, the mid pipe, the big rear silencer and the R34's single tailpipe at the
// right rear. Intake: each compressor draws from the airbox ahead of the engine; their outlets join
// and run forward to the front-mounted intercooler, and the cooled charge comes back up the -x side
// into the throttle pipe at the front of the plenum, which feeds the six throttles on short runners.
exhaustLayout nissanRb26Exhaust(const engineModel &e) {
    exhaustLayout L;
    const std::array<float, 4> CAST{0.34f, 0.32f, 0.30f, 1.f}, STEEL{0.55f, 0.53f, 0.50f, 1.f},
        ALU{0.62f, 0.62f, 0.60f, 1.f}, BLACK{0.08f, 0.08f, 0.09f, 1.f}, RUBBER{0.06f, 0.06f, 0.07f, 1.f},
        TIP{0.14f, 0.14f, 0.15f, 1.f}, PLENUM{0.20f, 0.20f, 0.21f, 1.f};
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
    const float DECK = e.cyls[0].deckY, HEAD_X = 0.5f * e.cyls[0].bore + 8.f;  // the head's side face

    // turbo frame (src/turbo.hpp) -> mesh: shaft +x -> mesh -z (compressor forward), the frame turned
    // ROLL deg about the shaft. Its ports, in its own frame (see engines/inline4_fit/inline4_fit.hpp):
    // turbine inlet (45.7, -96.6, 64.1) facing -y, turbine outlet (0, 0, 0) facing -x, compressor inlet
    // (196.8, 0, 0) facing +x, compressor outlet (153.3, 68.5, -85.5) facing -z
    const float ROLL = -30.f * static_cast<float>(PI) / 180.f, sr = std::sin(ROLL), cr = std::cos(ROLL);
    const vec3 TX{0.f, 0.f, -1.f}, TY{-sr, cr, 0.f}, TZ{cr, sr, 0.f};
    auto local = [&](const vec3 &at, float x, float y, float z) { return at + TX * x + TY * y + TZ * z; };
    const float T_X = 200.f, T_Y = -110.f;
    // each turbo's turbine inlet near the middle cylinder of its three, the two pushed SPREAD apart
    // (the front one forward, the rear one back): a turbo is ~197 mm along its shaft, and with the
    // inlets one bore pitch x 3 apart the front one's dump-pipe elbow and the rear one's inlet hose
    // would have to squeeze through an 85 mm gap into the rear compressor
    const float SPREAD = 45.f;
    const vec3 TF{T_X, T_Y, e.cyls[1].zCentre - SPREAD + 45.7f}, TR{T_X, T_Y, e.cyls[N - 2].zCentre + SPREAD + 45.7f};
    for (turboSpec *ts : {&L.turbo, &L.turbo2}) {
        ts->on = true;
        ts->x = TX; ts->y = TY; ts->z = TZ;
    }
    L.turbo.at = TF;
    L.turbo2.at = TR;

    // the cast flange along the head
    L.boxes.push_back({{HEAD_X - 2.f, DECK - 70.f, e.cyls[0].zCentre - 45.f}, {HEAD_X + 10.f, DECK - 20.f, e.cyls[N - 1].zCentre + 45.f},
                       {0.30f, 0.29f, 0.28f, 1.f}, 0.7f, 0.5f});
    // two three-into-one manifolds, each into its turbine; the dump pipe from each turbine outlet
    // drops down and back to the line under the car
    const float LINE_Y = 250.f;
    std::vector<int> dumps;
    for (int t = 0; t < 2; t++) {
        const vec3 T = t == 0 ? TF : TR;
        const vec3 IN = local(T, 45.7f, -96.6f, 64.1f), UP = TY * -1.f;  // the inlet, and the way it faces
        const vec3 MERGE = IN + UP * 40.f;
        std::vector<int> runners;
        for (int c = 3 * t; c < 3 * t + 3; c++) {
            float z = e.cyls[c].zCentre, py = DECK - 45.f;
            vec3 port = cylPoint(e, c, HEAD_X, py);
            runners.push_back(pipe({port, port + cylDir(e, c, 1.f, 0.f) * 35.f,
                                    {0.5f * (port.x + MERGE.x) + 10.f, 0.5f * (py + MERGE.y) - 25.f, 0.6f * z + 0.4f * MERGE.z},
                                    MERGE + UP * 22.f + vec3{0.f, 0.f, 0.35f * (z - MERGE.z)}, MERGE},
                                   18.f, 20.f, {}, CAST, false, c));
        }
        int feed = pipe({MERGE, IN + UP * -6.f}, 30.f, 28.f, runners, CAST);
        // the turbine outlet faces back (frame -x = mesh +z): a short elbow, then down
        const float x = T.x - 15.f - 45.f * t;  // the two run back side by side
        dumps.push_back(pipe({{T.x, T.y, T.z - 4.f}, {T.x, T.y, T.z + 25.f}, {T.x - 5.f, T.y + 70.f, T.z + 50.f},
                              {x, LINE_Y - 60.f, T.z + 85.f}, {x, LINE_Y, T.z + 160.f}, {x, LINE_Y, 420.f}},
                             30.f, 30.f, {feed}, STEEL));
    }
    // the dump pipes meet in the front pipe under the gearbox
    const float LINE_X = 165.f;
    int front = pipe({{LINE_X, LINE_Y, 415.f}, {LINE_X, LINE_Y, 470.f}}, 38.f, 38.f, dumps, STEEL);
    int cat = pipe({{LINE_X, LINE_Y, 465.f}, {LINE_X, LINE_Y, 640.f}}, 62.f, 62.f, {front}, ALU, true);
    L.pipes[cat].acoustic = pipeAcoustic::catalyst;
    int mid = pipe({{LINE_X, LINE_Y, 635.f}, {LINE_X, LINE_Y, 900.f}, {LINE_X, LINE_Y, 1060.f}}, 36.f, 36.f, {cat}, STEEL);
    int muf = pipe({{LINE_X, LINE_Y, 1055.f}, {LINE_X, LINE_Y, 1300.f}}, 90.f, 90.f, {mid}, ALU, true);
    L.pipes[muf].acoustic = pipeAcoustic::silencer;
    // the single big tailpipe, out to the right rear
    {
        vec3 a{LINE_X + 20.f, LINE_Y, 1295.f}, b{LINE_X + 110.f, LINE_Y + 10.f, 1350.f}, c{LINE_X + 110.f, LINE_Y + 10.f, 1390.f};
        int link = pipe({a, b, c}, 34.f, 34.f, {muf}, STEEL);
        pipe({{c.x, c.y, c.z - 5.f}, {c.x, c.y, c.z + 50.f}}, 50.f, 50.f, {link}, TIP, true);
        L.outlets.push_back({{c.x, c.y, c.z + 50.f}, {0.f, 0.f, 1.f}, 46.f});
    }

    // intake, cold side first: each compressor inlet draws through a rubber pipe from the airbox ahead
    // of the engine; the rear one swings out round the front turbo
    const float BOX_Z = e.cyls[0].zCentre - 260.f;
    for (int t = 0; t < 2; t++) {
        const vec3 T = t == 0 ? TF : TR, CIN = local(T, 196.8f, 0.f, 0.f);
        std::vector<vec3> pts = {CIN + vec3{0.f, 0.f, 4.f}, CIN + vec3{0.f, 0.f, -50.f}};
        if (t == 1) {
            pts.push_back({CIN.x + 170.f, CIN.y - 30.f, CIN.z - 110.f});
            pts.push_back({CIN.x + 170.f, CIN.y - 30.f, TF.z - 230.f});
        }
        pts.push_back({CIN.x + 40.f + 50.f * t, CIN.y - 40.f, BOX_Z + 20.f});
        pts.push_back({CIN.x + 40.f + 50.f * t, CIN.y - 40.f, BOX_Z - 30.f});
        int hose = pipe(pts, 36.f, 38.f, {}, RUBBER);
        L.pipes[hose].rough = 0.9f; L.pipes[hose].metal = 0.f;
    }
    L.boxes.push_back({{T_X - 20.f, T_Y - 200.f, BOX_Z - 200.f}, {T_X + 220.f, T_Y - 20.f, BOX_Z - 25.f}, BLACK, 0.85f, 0.f});
    // the front-mounted intercooler ahead of the crank snout: finned core between two end tanks
    const float IC_Z0 = e.cyls[0].zCentre - 520.f, IC_Z1 = IC_Z0 + 55.f, IC_Y0 = 40.f, IC_Y1 = 250.f, IC_L = -300.f, IC_R = 420.f;
    L.boxes.push_back({{IC_L + 40.f, IC_Y0, IC_Z0 + 5.f}, {IC_R - 40.f, IC_Y1, IC_Z1 - 5.f}, {0.10f, 0.10f, 0.11f, 1.f}, 0.8f, 0.4f});
    L.boxes.push_back({{IC_R - 40.f, IC_Y0 - 10.f, IC_Z0}, {IC_R, IC_Y1 + 10.f, IC_Z1}, ALU, 0.4f, 0.7f});
    L.boxes.push_back({{IC_L, IC_Y0 - 10.f, IC_Z0}, {IC_L + 40.f, IC_Y1 + 10.f, IC_Z1}, ALU, 0.4f, 0.7f});
    // hot side: each compressor outlet out, then down; the rear one runs forward low to meet the front
    // one, and the joined pipe goes on into the right end tank
    const vec3 JOIN{T_X + 30.f, 150.f, e.cyls[0].zCentre - 120.f};
    for (int t = 0; t < 2; t++) {
        const vec3 T = t == 0 ? TF : TR, COUT = local(T, 153.3f, 68.5f, -85.5f), OUT = TZ * -1.f;
        std::vector<vec3> pts = {COUT + OUT * -4.f, COUT + OUT * 30.f, COUT + OUT * 45.f + vec3{0.f, 60.f, 0.f}};
        if (t == 1) pts.push_back({COUT.x + OUT.x * 45.f, 150.f, COUT.z - 60.f});
        pts.push_back({JOIN.x, JOIN.y, JOIN.z + 40.f});
        pts.push_back(JOIN);
        pipe(pts, 26.f, 26.f, {}, ALU);
    }
    pipe({JOIN, {JOIN.x, JOIN.y, IC_Z1 + 80.f}, {IC_R - 20.f, 150.f, IC_Z1 + 30.f}, {IC_R - 20.f, 150.f, IC_Z1 - 10.f}},
         32.f, 32.f, {}, ALU);
    // cold side: out of the left end tank and up the -x side to the throttle pipe on the plenum's front
    const float PLEN_X0 = -HEAD_X - 85.f, PLEN_X1 = -HEAD_X - 20.f, PLEN_Y0 = DECK - 95.f, PLEN_Y1 = DECK - 20.f;
    const float PLEN_Z0 = e.cyls[0].zCentre - 55.f, PLEN_Z1 = e.cyls[N - 1].zCentre + 55.f;
    const float THR_X = 0.5f * (PLEN_X0 + PLEN_X1), THR_Y = 0.5f * (PLEN_Y0 + PLEN_Y1);
    pipe({{IC_L + 20.f, 150.f, IC_Z1 - 10.f}, {IC_L + 20.f, 150.f, IC_Z1 + 40.f}, {IC_L + 40.f, 20.f, IC_Z1 + 120.f},
          {THR_X - 40.f, THR_Y + 40.f, PLEN_Z0 - 120.f}, {THR_X, THR_Y, PLEN_Z0 - 45.f}}, 34.f, 34.f, {}, ALU);
    L.boxes.push_back({{THR_X - 40.f, THR_Y - 40.f, PLEN_Z0 - 48.f}, {THR_X + 40.f, THR_Y + 40.f, PLEN_Z0 - 2.f}, BLACK, 0.5f, 0.6f});
    // the plenum along the head, and each port's short runner with its own throttle body
    L.boxes.push_back({{PLEN_X0, PLEN_Y0, PLEN_Z0}, {PLEN_X1, PLEN_Y1, PLEN_Z1}, PLENUM, 0.6f, 0.4f});
    for (int c = 0; c < N; c++) {
        float z = e.cyls[c].zCentre;
        int r = pipe({{PLEN_X1 - 5.f, THR_Y, z}, {-HEAD_X + 2.f, DECK - 45.f, z}}, 21.f, 19.f, {}, ALU);
        L.pipes[r].rough = 0.5f; L.pipes[r].metal = 0.7f;
        vec3 m{0.5f * (PLEN_X1 - HEAD_X), 0.5f * (THR_Y + DECK - 45.f), z};
        L.boxes.push_back({{m.x - 12.f, m.y - 26.f, z - 26.f}, {m.x + 12.f, m.y + 26.f, z + 26.f}, BLACK, 0.5f, 0.6f});
    }
    return L;
}

const engineType &nissanRb26TunedType();  // --tuned yes, below

const engineType &nissanRb26Type() {
    static const engineType T = [] {
        engineType t;
        t.id = "rb26";
        t.aliases = "r34 gtr gt-r r34-gtr skyline skyline-gtr nissan nissan-rb26 rb26dett bnr34 inline6 i6";
        t.name = "Nissan Skyline GT-R (R34)";
        t.summary = "Nissan Skyline GT-R (R34): RB26DETT twin-turbo inline-6, 2568 cc, Getrag 6-speed manual, ATTESA E-TS AWD";
        t.label = "Nissan RB26DETT inline-6, 2568 cc twin turbo";
        t.firingLabel = "1-5-3-6-2-4";
        t.windowTitle = "Nissan Skyline GT-R (R34) RB26DETT";
        t.credit = "RB26 built from \"Inline-4 Engine\" by rafaelaraujo55, CC-BY-4.0";
        t.meshFile = "engines/nissan_rb26/rb26.mesh";
        t.buildHint = "python3 -I engines/nissan_rb26/build_rb26.py";
        t.bike = false;
        t.boost = builtInBoost::turbo;  // factory twin turbos: always on
        t.engine = nissanRb26Params;
        t.drive = nissanRb26DriveParams;
        t.physTest = physicsTestCar;
        t.car = nissanRb26Car;
        t.exhaust = nissanRb26Exhaust;
        t.turboMeshFile = "engines/inline4_fit/turbo.mesh";
        t.turboBuildHint = "python3 -I engines/inline4_fit/build_turbo.py (needs make assets)";
        t.turboFallbackMeshFile = "engines/audi_rs3/rs3_turbo.mesh";
        t.turboCredit = "turbos: \"Car Turbocharger\" by ml-design, CC-BY-4.0";
        t.hudFiringLine = true;
        t.variants = {{"tuned", nissanRb26TunedType}};
        return t;
    }();
    return T;
}

// ---- --tuned yes: a 1000+ hp twin-turbo build on the stock 2568 cc --------------------------------------
// After documented 1000 hp-class RB26 builds (estimates, not one car):
//   - SP Engineering's ~1000 hp R34 (GT Spirit, 2012): twin Garrett GT35 turbos, 264 deg cams, 1000 cc
//     injectors, a three-row front-mount intercooler, a Holinger sequential box and an OS Giken
//     triple-plate clutch;
//   - DSPORT's 844 whp R32 GT-R (2022): a 2.6 L RB26 (86.5 x 73.7) on 28 psi of E98, 8.2:1, Kelford 272
//     cams, forged pistons and rods, 1700 cc injectors, 844 whp at 8400 rpm (~1000 hp at the crank),
//     redline 8500;
//   - Garage Yahata's 1000 PS BNR32 (Option / Motor-Fan): 2.4 kg/cm2 of boost, a 9000 rpm limiter.
// So: the stock bore and stroke (the variant shares the stock mesh) with forged pistons and rods, 272 /
// 264 deg cams, two GT35-class ball-bearing turbos on tubular manifolds with external wastegates,
// ~2.3 bar on E85, a big front-mount core, a 90 mm throttle into a fabricated plenum, a 9000 rpm limiter,
// a 3.5 in straight pipe (no catalyst, no silencer); a 6-speed sequential dog box and a triple-plate
// clutch behind it.
engineParams nissanRb26TunedParams() {
    engineParams P = nissanRb26Params();
    P.ivc = 253.0 * DEGR;           // 272 deg intake cam: closes later, breathes at the top end
    P.evo = 469.0 * DEGR;           // 264 deg exhaust cam: opens earlier
    P.mRecip = 0.60;                // forged pistons and H-beam rods
    P.inertia = 0.15;               // a lightened flywheel and the triple-plate clutch
    P.throttleArea = 6.4e-3;        // a 90 mm drive-by-wire throttle into the plenum
    P.vManifold = 4.5e-3;           // fabricated plenum
    P.revLimit = 9000.0; P.revResume = 8750.0;
    P.afr = 9.8; P.lhv = 29.2e6;    // E85: about the same energy per kg of air as petrol, a cooler charge
    // calibrated with --engine-type rb26 --tuned yes --phystest to ~1070 hp at the limiter: the big cams
    // and ported head breathe best high up
    P.veBase = 0.86; P.vePeak = 0.26; P.veRpm = 7800.0; P.veWidth = 4000.0;
    P.ramLen = 0.24;                // shorter runners off the fabricated plenum
    P.sparkHigh = 28.0; P.sparkSpan = 5000.0;
    P.rpmScale = 10000.0;
    turboParams &T = P.turbo;
    // two GT35-class turbos as one (see nissanRb26Params): each a ~82 mm compressor wheel and a
    // ~68 mm turbine, on full boost from ~4500 rpm; external wastegates. The ECU holds ~2.5 bar to the
    // limiter (Garage Yahata ran 2.4 kg/cm2; no taper: the big turbines do not choke)
    T.boostMap = 355e3;             // ~2.5 bar
    T.boostFallRpm = 0.0;
    T.inertia = 2 * 6.0e-5;
    T.maxRpm = 150000.0;
    T.prRef = 5.2; T.rpmRef = 140000.0;
    T.flowPeakRef = 0.22;
    T.chokeFall = 0.03;
    T.ductLA = 0.6 / (2 * 3.5e-3);  // two 3 in inlets
    T.vCharge = 9.0e-3;             // the three-row core and its 3 in pipes
    T.icDrop = 0.12e5;              // a big three-row core: ~0.08 bar at full flow
    T.icEffStill = 0.6; T.icEffMoving = 0.9;
    // two big (~50 mm) blow-off valves on softer springs (open at 0.18 bar over the manifold), so the big
    // compressors, still spinning fast on a lift-off, do not surge; still shut against the intercooler's
    // drop at full throttle
    T.bovArea = 2 * 1.2e-3;
    T.bovCrack = 18e3;
    T.etaC = 0.76; T.etaT = 0.72;   // ball-bearing cores, modern wheels
    T.turbineArea = 2 * 0.70e-3;
    T.wastegateArea = 2 * 2.0e-3;   // external wastegates
    T.vExhaust = 3.4e-3;
    T.bearingLoss = 2 * 0.8e-6;
    T.knockRetard = 1.5;            // E85 resists knock: little retard per bar
    T.tExhLight = 850.0; T.tExhFull = 1180.0;
    // straight pipe, 3.5 in, no catalyst or silencer: the open pipe rings harder, louder, much more
    // crackle; the bigger turbos' whistle kept as low as the stock car's
    soundParams &S = P.sound;
    S.pipeLength = 2.5;
    S.pipeLowHz = 2900.0;
    S.pipeReflect = 0.68;
    S.popChance = 0.85;
    S.intakeGain = 0.8;
    S.burble = 2.8;
    S.drive = 0.07;                 // set from --wav: peak ~0.84 (the straight pipe is far louder; the gain comes down)
    return P;
}

// a Holinger-style 6-speed sequential dog box: taller ratios for 9000 rpm (estimates: the
// ratio sets are optional and not published per car), on the stock 3.545 final drive. Flat shifts
// with an ignition cut (~0.05 s), a triple-plate clutch for ~1000 N m, a little lighter (no catalyst,
// lighter wheels)
drivetrainParams nissanRb26TunedDriveParams() {
    drivetrainParams P = nissanRb26DriveParams();
    // spaced so 6th is tall enough that the car tops out against the air (~423 km/h at ~8750 rpm), not
    // on the 9000 limiter
    P.ratios = {0.0, 2.90, 2.02, 1.52, 1.20, 0.94, 0.72};
    P.reverseRatio = 3.00;
    P.carMass = 1610.0;
    P.wheelInertia = 4.3;
    P.clutchCapacity = 1400.0;
    P.clutchStiffness = 900.0;
    P.inputInertia = 0.025;
    P.shiftOpen = 0.04; P.shiftClose = 0.06;  // flat shifts on the dog box
    P.sportUp = 8700.0; P.sportDown = 6000.0;
    P.launchPedal = 4500.0;         // launch high, near 6000-6500, where the big turbos are making boost
    P.upPedal = 6700.0;             // full pedal: change up at 8700, just under the 9000 limiter
    P.downMax = 8000.0; P.kickMax = 8000.0; P.loadDownMax = 6500.0;
    P.pickRpm = 3500.0; P.pickMax = 8000.0;
    P.openRpm = 1200.0; P.idleOpenRpm = 1300.0;  // the light flywheel: open the clutch sooner when braking
    return P;
}

carSpec nissanRb26TunedCar() {
    carSpec S = nissanRb26Car();
    S.name = "Nissan RB26DETT (1000 hp twin turbo)";
    S.idleLo = 840; S.idleHi = 1000;
    S.toLimiterLo = 0.4; S.toLimiterHi = 3.5;
    S.liftLo = 750; S.liftHi = 1300;
    S.sweepTo = 9000;
    S.torqueWhat = "peak torque (1000 hp builds: ~850-950 N m)"; S.torqueLo = 820; S.torqueHi = 1000;
    S.torqueRpmLo = 5500; S.torqueRpmHi = 8000;
    S.powerWhat = "peak power (at least 1000 hp = 746 kW)"; S.powerLo = 746; S.powerHi = 840;
    S.powerRpmLo = 7500; S.powerRpmHi = 9000;
    // GT35-class turbos on a 2.6 L come on boost at ~4500-5000 rpm: little torque below that
    S.torqueAt = {{4000, 200, 700}, {7000, 800, 1000}};
    S.powerAt = {{8000, 700, 840}, {9000, 680, 840}};
    S.cylMaxLo = 140; S.cylMaxHi = 230;            // forged pistons and rods, E85
    S.turboMaxLo = 100; S.turboMaxHi = 155;
    S.boostCheckRpm = 6000;                         // the big turbos are on full boost from here
    S.spoolRpm = 5000; S.spoolLo = 0.3; S.spoolHi = 3.0;
    S.carWhat = "1610 kg with driver, 6-speed sequential dog box, ATTESA E-TS, twin GT35-class turbos";
    // 1000 hp R34s on the street: 0-100 km/h ~3 s (traction-limited), quarter mile ~9.5-10 s; the
    // simulator has no grip limit
    S.zeroTo100What = "0-100 km/h (1000 hp builds: ~3 s)"; S.zeroTo100Lo = 2.2; S.zeroTo100Hi = 3.8;
    S.zeroTo200What = "0-200 km/h (1000 hp builds: ~6-8 s)"; S.zeroTo200Lo = 5.0; S.zeroTo200Hi = 9.0;
    S.launchLo = 3500; S.launchHi = 8500;
    S.wotUpLo = 8300;
    // at 35% pedal it holds 5th up a 15% hill: a 30% one makes it change down
    S.hillGrade = 0.30;
    return S;
}

// the tuned car's exhaust: a straight pipe. The stock route with the dump pipes and the front pipe at 3
// and 3.5 in, and 3.5 in straight pipe where the catalyst and the rear silencer were, to a bigger blued
// titanium tip: nothing in the way
exhaustLayout nissanRb26TunedExhaust(const engineModel &e) {
    exhaustLayout L = nissanRb26Exhaust(e);
    const std::array<float, 4> STEEL{0.55f, 0.53f, 0.50f, 1.f}, BLUED{0.42f, 0.40f, 0.55f, 1.f};
    for (pipeSpec &p : L.pipes) {
        if (p.r0 == 30.f && p.r1 == 30.f && !p.from.empty()) { p.r0 = p.r1 = 38.f; }   // the dump pipes, 3 in
        else if (p.r0 == 38.f && p.r1 == 38.f) { p.r0 = p.r1 = 45.f; }                // the front pipe, 3.5 in
        else if (p.r0 == 62.f && p.r1 == 62.f) {                                     // catalyst: straight pipe
            p.r0 = p.r1 = 45.f; p.rgba = STEEL; p.capStart = p.capEnd = false;
            p.acoustic = pipeAcoustic::automatic;
        } else if (p.r0 == 36.f && p.r1 == 36.f) { p.r0 = p.r1 = 45.f; }              // the mid pipe
        else if (p.r0 == 90.f && p.r1 == 90.f) {                                     // silencer: straight pipe
            p.r0 = p.r1 = 45.f; p.rgba = STEEL; p.capStart = p.capEnd = false;
            p.acoustic = pipeAcoustic::automatic;
        }
        else if (p.r0 == 34.f && p.r1 == 34.f && !p.from.empty()) { p.r0 = p.r1 = 42.f; }  // the link to the tip
        else if (p.r0 == 50.f && p.r1 == 50.f) { p.r0 = p.r1 = 58.f; p.rgba = BLUED; p.metal = 0.95f; p.rough = 0.25f; }
    }
    for (outletSpec &o : L.outlets) o.r = 54.f;
    return L;
}

const engineType &nissanRb26TunedType() {
    static const engineType T = [] {
        engineType t = nissanRb26Type();
        t.id = "rb26-tuned";
        t.name = "Nissan Skyline GT-R (R34, 1000 hp)";
        t.summary = "Nissan Skyline GT-R (R34) RB26DETT, 1000 hp build: twin GT35-class turbos, ~2.3 bar on E85, forged internals, 9000 limiter, straight pipe, sequential dog box";
        t.label = "Nissan RB26DETT inline-6, 2568 cc, 1000 HP TWIN TURBO";
        t.windowTitle = "Nissan Skyline GT-R (R34) RB26DETT (1000 hp)";
        t.hudTag = "1000 HP";
        t.engine = nissanRb26TunedParams;
        t.drive = nissanRb26TunedDriveParams;
        t.car = nissanRb26TunedCar;
        t.exhaust = nissanRb26TunedExhaust;
        t.variants.clear();  // a variant has no variants of its own
        return t;
    }();
    return T;
}

REGISTER_ENGINE(nissanRb26Type, 16);
