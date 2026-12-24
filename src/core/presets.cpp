// Built-in engine presets. Figures are modelled on well-known production engines; they are
// representative rather than manufacturer-exact (cam timing and pipe dimensions in particular).
#include "config.hpp"
#include "constants.hpp"

namespace ss {

namespace {

EngineConfig carBase() {
    EngineConfig c;
    c.category = "car";
    c.sound.camTeeth = 0;
    return c;
}

EngineConfig bikeBase() {
    EngineConfig c;
    c.category = "bike";
    c.intake.itb = true;
    c.exhaust.midLength = 0.0;
    c.exhaust.popRate = 8;
    c.limiterSparkCut = true;
    c.vehicle.mass = 270; c.vehicle.wheelRadius = 0.31; c.vehicle.cdA = 0.45; c.vehicle.crr = 0.018;
    c.vehicle.clutchTorque = 160; c.vehicle.quickshifter = true;
    c.vehicle.gears = {2.6, 1.95, 1.55, 1.3, 1.15, 1.04};
    c.vehicle.finalDrive = 4.6;
    c.sound.primaryTeeth = 0;
    return c;
}

std::vector<EngineConfig> build() {
    std::vector<EngineConfig> v;

    // ---------------------------------------------------------------- cars
    {   // Inline-3 1.0 L (VW EA211 1.0 MPI-like)
        EngineConfig c = carBase();
        c.name = "i3"; c.description = "1.0 L inline-3, DOHC 12v, port injected (VW EA211 MPI-like)";
        setCylinders(c, {0, 0, 0}, {0, 240, 480});
        c.bore = 0.0745; c.stroke = 0.0764; c.conrod = 0.140; c.compression = 10.5;
        c.valves = {2, 0.0275, 0.0085, 5, 40, 2, 0.0235, 0.0080, 40, 5, 0.62};
        c.intake.plenumVolume = 0.0018; c.intake.runnerLength = 0.32; c.intake.runnerDia = 0.032;
        c.intake.throttleDia = 0.046; c.intake.airboxVolume = 0.006; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.050;
        c.exhaust.headerLength = 0.35; c.exhaust.headerDia = 0.035; c.exhaust.groups = {{0, 1, 2}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.042; c.exhaust.midLength = 1.3; c.exhaust.midDia = 0.045;
        c.exhaust.mufflerChambers = 2; c.exhaust.mufflerLength = 0.65; c.exhaust.mufflerDia = 0.105; c.exhaust.mufflerAbsorption = 0.38;
        c.exhaust.tailLength = 0.45; c.exhaust.tailDia = 0.042; c.exhaust.headerTemp = 950;
        c.flywheelInertia = 0.11; c.recipMass = 0.32; c.idleRpm = 800; c.redlineRpm = 6300; c.limiterRpm = 6450;
        c.burnDuration = 42;
        c.vehicle.mass = 1150; c.vehicle.gears = {3.62, 1.95, 1.28, 0.97, 0.76}; c.vehicle.finalDrive = 4.17; c.vehicle.clutchTorque = 220;
        v.push_back(c);
    }
    {   // Inline-4 2.0 L (Honda K20-like)
        EngineConfig c = carBase();
        c.name = "i4"; c.description = "2.0 L inline-4, DOHC 16v, 4-2-1 headers (Honda K20-like)";
        setCylinders(c, {0, 0, 0, 0}, {0, 540, 180, 360});            // firing order 1-3-4-2
        c.bore = 0.086; c.stroke = 0.086; c.conrod = 0.139; c.compression = 11.0;
        c.valves = {2, 0.035, 0.0115, 15, 50, 2, 0.030, 0.0105, 45, 12, 0.62};
        c.intake.plenumVolume = 0.0032; c.intake.runnerLength = 0.38; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.062; c.intake.airboxVolume = 0.009; c.intake.snorkelLength = 0.35; c.intake.snorkelDia = 0.070;
        c.exhaust.headerLength = 0.45; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 3}, {1, 2}};
        c.exhaust.collectorLength = 0.40; c.exhaust.collectorDia = 0.048; c.exhaust.midLength = 1.5; c.exhaust.midDia = 0.057;
        c.exhaust.mufflerChambers = 2; c.exhaust.mufflerLength = 0.72; c.exhaust.mufflerDia = 0.118; c.exhaust.mufflerAbsorption = 0.40;
        c.exhaust.tailLength = 0.40; c.exhaust.tailDia = 0.057;
        c.flywheelInertia = 0.13; c.recipMass = 0.42; c.idleRpm = 750; c.redlineRpm = 7800; c.limiterRpm = 8000;
        c.burnDuration = 40;
        c.vehicle.mass = 1250; c.vehicle.gears = {3.27, 2.13, 1.52, 1.15, 0.92, 0.74}; c.vehicle.finalDrive = 4.76; c.vehicle.clutchTorque = 300;
        v.push_back(c);
    }
    {   // Turbocharged Inline-4 2.0 L (Evo / rally hot-hatch-like)
        EngineConfig c = carBase();
        c.name = "i4turbo"; c.description = "2.0 L turbo inline-4, 1.4 bar boost, BOV flutter, overrun pops (Evo / WRC-like)";
        setCylinders(c, {0, 0, 0, 0}, {0, 540, 180, 360});
        c.bore = 0.085; c.stroke = 0.088; c.conrod = 0.150; c.compression = 8.8;
        c.valves = {2, 0.034, 0.0102, 10, 48, 2, 0.030, 0.0098, 48, 10, 0.62};
        c.intake.plenumVolume = 0.0034; c.intake.runnerLength = 0.30; c.intake.runnerDia = 0.042;
        c.intake.throttleDia = 0.064; c.intake.airboxVolume = 0.009; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.072;
        c.exhaust.headerLength = 0.40; c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0, 3}, {1, 2}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.056; c.exhaust.midLength = 1.6; c.exhaust.midDia = 0.070;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.55; c.exhaust.mufflerDia = 0.125; c.exhaust.mufflerAbsorption = 0.42;
        c.exhaust.tailLength = 0.35; c.exhaust.tailDia = 0.076; c.exhaust.popRate = 18;
        c.exhaust.rasp = 1.1; c.exhaust.crackle = 0.65;
        c.boost = {"turbo", 1.40, 2900.0, 0.38, 1.15, 0.85, 0.74};
        c.decelFuelCut = false; c.limiterSparkCut = true;
        c.flywheelInertia = 0.13; c.recipMass = 0.45; c.idleRpm = 850; c.redlineRpm = 7200; c.limiterRpm = 7450;
        c.burnDuration = 43;
        c.vehicle.mass = 1420; c.vehicle.gears = {2.92, 1.95, 1.41, 1.03, 0.72}; c.vehicle.finalDrive = 4.53; c.vehicle.clutchTorque = 550;
        v.push_back(c);
    }
    {   // Boxer-4 2.5 L with unequal-length headers (Subaru EJ25-like rumble)
        EngineConfig c = carBase();
        c.name = "boxer4"; c.description = "2.5 L flat-4, unequal-length headers — the classic boxer rumble (Subaru EJ25-like)";
        setCylinders(c, {90, -90, 90, -90}, {0, 360, 180, 540}, {0, 1, 0, 1});   // firing order 1-3-2-4
        c.cylinders[0].headerLength = 0.30; c.cylinders[1].headerLength = 0.80;
        c.cylinders[2].headerLength = 0.45; c.cylinders[3].headerLength = 0.95;
        c.bore = 0.0995; c.stroke = 0.079; c.conrod = 0.1305; c.compression = 10.0;
        c.valves = {2, 0.036, 0.0095, 8, 45, 2, 0.031, 0.0090, 45, 8, 0.62};
        c.intake.plenumVolume = 0.004; c.intake.runnerLength = 0.40; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.065; c.intake.airboxVolume = 0.010; c.intake.snorkelLength = 0.35; c.intake.snorkelDia = 0.070;
        c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0, 1, 2, 3}};
        c.exhaust.collectorLength = 0.30; c.exhaust.collectorDia = 0.055; c.exhaust.midLength = 1.6; c.exhaust.midDia = 0.060;
        c.exhaust.mufflerChambers = 2; c.exhaust.mufflerLength = 0.72; c.exhaust.mufflerDia = 0.120; c.exhaust.mufflerAbsorption = 0.32;
        c.exhaust.tailLength = 0.40; c.exhaust.tailDia = 0.065;
        c.flywheelInertia = 0.15; c.recipMass = 0.55; c.idleRpm = 700; c.redlineRpm = 6500; c.limiterRpm = 6700;
        c.burnDuration = 46;
        c.vehicle.mass = 1450; c.vehicle.gears = {3.45, 1.95, 1.37, 0.97, 0.74}; c.vehicle.finalDrive = 4.11; c.vehicle.clutchTorque = 400;
        v.push_back(c);
    }
    {   // Rally Inline-5 Turbo 2.2 L (Audi Quattro / RS3-like offbeat warble + flutter)
        EngineConfig c = carBase();
        c.name = "i5turbo"; c.description = "2.2 L 5-cyl rally turbo, 1.5 bar boost, surge flutter & bangs (Quattro-like)";
        setCylinders(c, {0, 0, 0, 0, 0}, {0, 288, 576, 144, 432}); // 1-2-4-5-3 firing
        c.cylinders[0].headerLength = 0.40; c.cylinders[1].headerLength = 0.50;
        c.cylinders[2].headerLength = 0.45; c.cylinders[3].headerLength = 0.56;
        c.cylinders[4].headerLength = 0.42;
        c.bore = 0.081; c.stroke = 0.0864; c.conrod = 0.144; c.compression = 8.4;
        c.valves = {2, 0.032, 0.0102, 16, 52, 2, 0.028, 0.0098, 52, 16, 0.62};
        c.intake.plenumVolume = 0.0038; c.intake.runnerLength = 0.32; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.068; c.intake.airboxVolume = 0.010; c.intake.snorkelLength = 0.32; c.intake.snorkelDia = 0.076;
        c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0, 1, 2, 3, 4}};
        c.exhaust.collectorLength = 0.22; c.exhaust.collectorDia = 0.056; c.exhaust.midLength = 1.6; c.exhaust.midDia = 0.076;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.45; c.exhaust.mufflerDia = 0.115; c.exhaust.mufflerAbsorption = 0.30;
        c.exhaust.tailLength = 0.35; c.exhaust.tailDia = 0.076;
        c.exhaust.rasp = 1.25; c.exhaust.crackle = 0.85; c.exhaust.popRate = 24;
        c.boost = {"turbo", 1.50, 3100.0, 0.40, 1.25, 0.95, 0.72};
        c.decelFuelCut = false; c.limiterSparkCut = true;
        c.flywheelInertia = 0.12; c.recipMass = 0.42; c.idleRpm = 950; c.redlineRpm = 7800; c.limiterRpm = 8050;
        c.burnDuration = 43; c.cyclicVariability = 0.065;
        c.vehicle.mass = 1220; c.vehicle.gears = {3.25, 2.18, 1.54, 1.15, 0.89, 0.72}; c.vehicle.finalDrive = 4.11; c.vehicle.clutchTorque = 620;
        c.sound.camTeeth = 0; c.sound.primaryTeeth = 14;
        v.push_back(c);
    }
    {   // Air-cooled Flat-Six 3.6 L (Porsche 911-like raspy howl + valve/fin clatter)
        EngineConfig c = carBase();
        c.name = "flat6"; c.description = "3.6 L air-cooled flat-6, dual X-pipe, raspy howl & fin clatter (911-like)";
        setCylinders(c, {90, 90, 90, -90, -90, -90}, {0, 240, 480, 360, 600, 120}, {0, 0, 0, 1, 1, 1}); // 1-6-2-4-3-5
        c.bore = 0.100; c.stroke = 0.0764; c.conrod = 0.127; c.compression = 11.3;
        c.valves = {1, 0.050, 0.0122, 16, 52, 1, 0.043, 0.0115, 50, 16, 0.62};
        c.intake.plenumVolume = 0.0046; c.intake.runnerLength = 0.34; c.intake.runnerDia = 0.044;
        c.intake.throttleDia = 0.072; c.intake.airboxVolume = 0.010; c.intake.snorkelLength = 0.28; c.intake.snorkelDia = 0.078;
        c.exhaust.headerLength = 0.46; c.exhaust.headerDia = 0.043; c.exhaust.groups = {{0, 1, 2}, {3, 4, 5}};
        c.exhaust.collectorLength = 0.28; c.exhaust.collectorDia = 0.056; c.exhaust.dual = true; c.exhaust.crossover = true;
        c.exhaust.crossoverDia = 0.054; c.exhaust.midLength = 0.55; c.exhaust.midDia = 0.060;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.35; c.exhaust.mufflerDia = 0.120; c.exhaust.mufflerAbsorption = 0.32;
        c.exhaust.tailLength = 0.32; c.exhaust.tailDia = 0.062;
        c.exhaust.rasp = 1.18; c.exhaust.crackle = 0.35; c.exhaust.popRate = 10;
        c.airCooled = true; c.flywheelInertia = 0.14; c.recipMass = 0.50;
        c.idleRpm = 850; c.redlineRpm = 7600; c.limiterRpm = 7800;
        c.burnDuration = 42; c.cyclicVariability = 0.055;
        c.sound.mechGain = 1.5; c.sound.finRinging = 0.85;
        c.vehicle.mass = 1370; c.vehicle.gears = {3.82, 2.15, 1.56, 1.21, 0.97, 0.78}; c.vehicle.finalDrive = 3.44; c.vehicle.clutchTorque = 450;
        v.push_back(c);
    }
    {   // Turbo Straight-Six 3.0 L (Supra / 2JZ-like smooth six + big single turbo BOV)
        EngineConfig c = carBase();
        c.name = "i6turbo"; c.description = "3.0 L inline-6 single turbo, 1.4 bar boost & crisp BOV (2JZ-like)";
        setCylinders(c, {0, 0, 0, 0, 0, 0}, {0, 480, 240, 600, 120, 360}); // 1-5-3-6-2-4
        c.bore = 0.086; c.stroke = 0.086; c.conrod = 0.142; c.compression = 8.8;
        c.valves = {2, 0.0335, 0.0102, 12, 48, 2, 0.029, 0.0098, 48, 12, 0.62};
        c.intake.plenumVolume = 0.0046; c.intake.runnerLength = 0.34; c.intake.runnerDia = 0.042;
        c.intake.throttleDia = 0.078; c.intake.airboxVolume = 0.012; c.intake.snorkelLength = 0.34; c.intake.snorkelDia = 0.084;
        c.exhaust.headerLength = 0.46; c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0, 1, 2, 3, 4, 5}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.062; c.exhaust.midLength = 1.7; c.exhaust.midDia = 0.082;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.48; c.exhaust.mufflerDia = 0.140; c.exhaust.mufflerAbsorption = 0.36;
        c.exhaust.tailLength = 0.45; c.exhaust.tailDia = 0.085;
        c.exhaust.rasp = 1.05; c.exhaust.crackle = 0.55; c.exhaust.popRate = 14;
        c.boost = {"turbo", 1.40, 3200.0, 0.48, 1.25, 0.15, 0.76}; // clean BOV hiss!
        c.limiterSparkCut = true;
        c.flywheelInertia = 0.18; c.recipMass = 0.45; c.idleRpm = 800; c.redlineRpm = 7600; c.limiterRpm = 7850;
        c.burnDuration = 42;
        c.vehicle.mass = 1550; c.vehicle.gears = {3.83, 2.36, 1.68, 1.31, 1.00, 0.79}; c.vehicle.finalDrive = 3.27; c.vehicle.clutchTorque = 780;
        v.push_back(c);
    }
    {   // 90-degree V4 2.0 L car engine (shared-pin 180-deg crank, 270-180-90-180 cadence)
        EngineConfig c = carBase();
        c.name = "v4"; c.description = "2.0 L 90-deg V4, DOHC 16v, shared-pin crank (0-270-450-540 firing)";
        // Bank A (-45): cyl 1 & 3; Bank B (+45): cyl 2 & 4. Pins: 315 (cyl 1+2), 135 (cyl 3+4).
        setCylinders(c, {-45, 45, -45, 45}, {0, 450, 540, 270}, {0, 1, 0, 1});
        c.bore = 0.088; c.stroke = 0.082; c.conrod = 0.138; c.compression = 11.2;
        c.valves = {2, 0.034, 0.0108, 12, 48, 2, 0.029, 0.0100, 45, 10, 0.62};
        c.intake.plenumVolume = 0.0034; c.intake.runnerLength = 0.34; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.062; c.intake.airboxVolume = 0.009; c.intake.snorkelLength = 0.32; c.intake.snorkelDia = 0.068;
        c.exhaust.headerLength = 0.48; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 2}, {1, 3}};
        c.exhaust.collectorLength = 0.35; c.exhaust.collectorDia = 0.050; c.exhaust.midLength = 1.4; c.exhaust.midDia = 0.056;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.50; c.exhaust.mufflerDia = 0.120; c.exhaust.mufflerAbsorption = 0.35;
        c.exhaust.tailLength = 0.38; c.exhaust.tailDia = 0.056;
        c.flywheelInertia = 0.13; c.recipMass = 0.43; c.idleRpm = 800; c.redlineRpm = 7500; c.limiterRpm = 7700;
        c.burnDuration = 41;
        c.vehicle.mass = 1280; c.vehicle.gears = {3.27, 2.13, 1.52, 1.15, 0.92, 0.74}; c.vehicle.finalDrive = 4.44; c.vehicle.clutchTorque = 320;
        v.push_back(c);
    }
    {   // 60-degree V6 3.5 L (Toyota 2GR-like)
        EngineConfig c = carBase();
        c.name = "v6"; c.description = "3.5 L 60-deg V6, DOHC 24v, Y-pipe into single muffler (Toyota 2GR-like)";
        setCylinders(c, {-30, 30, -30, 30, -30, 30}, {0, 120, 240, 360, 480, 600}, {0, 1, 0, 1, 0, 1});
        c.bore = 0.094; c.stroke = 0.083; c.conrod = 0.1555; c.compression = 10.8;
        c.valves = {2, 0.036, 0.0105, 10, 50, 2, 0.029, 0.0095, 45, 10, 0.62};
        c.intake.plenumVolume = 0.0045; c.intake.runnerLength = 0.45; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.074; c.intake.airboxVolume = 0.011; c.intake.snorkelLength = 0.40; c.intake.snorkelDia = 0.075;
        c.exhaust.headerLength = 0.45; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 2, 4}, {1, 3, 5}};
        c.exhaust.collectorLength = 0.35; c.exhaust.collectorDia = 0.055; c.exhaust.midLength = 1.6; c.exhaust.midDia = 0.063;
        c.exhaust.mufflerChambers = 2; c.exhaust.mufflerLength = 0.72; c.exhaust.mufflerDia = 0.122; c.exhaust.mufflerAbsorption = 0.38;
        c.exhaust.tailLength = 0.40; c.exhaust.tailDia = 0.063;
        c.flywheelInertia = 0.17; c.recipMass = 0.52; c.idleRpm = 700; c.redlineRpm = 6800; c.limiterRpm = 6900;
        c.burnDuration = 42;
        c.vehicle.mass = 1600; c.vehicle.gears = {3.94, 2.37, 1.56, 1.16, 0.85, 0.67}; c.vehicle.finalDrive = 3.6; c.vehicle.clutchTorque = 450;
        v.push_back(c);
    }
    {   // Twin-turbo 60-deg V6 3.0 L (VR30 / GT-like)
        EngineConfig c = carBase();
        c.name = "v6turbo"; c.description = "3.0 L twin-turbo 60-deg V6, 1.2 bar boost, dual exhaust (GT / VR30-like)";
        setCylinders(c, {-30, 30, -30, 30, -30, 30}, {0, 120, 240, 360, 480, 600}, {0, 1, 0, 1, 0, 1});
        c.bore = 0.086; c.stroke = 0.086; c.conrod = 0.148; c.compression = 9.5;
        c.valves = {2, 0.034, 0.0100, 10, 48, 2, 0.029, 0.0095, 46, 10, 0.62};
        c.intake.plenumVolume = 0.0044; c.intake.runnerLength = 0.36; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.074; c.intake.airboxVolume = 0.011; c.intake.snorkelLength = 0.34; c.intake.snorkelDia = 0.078;
        c.exhaust.headerLength = 0.40; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 2, 4}, {1, 3, 5}};
        c.exhaust.collectorLength = 0.30; c.exhaust.collectorDia = 0.056; c.exhaust.dual = true; c.exhaust.crossover = true;
        c.exhaust.crossoverDia = 0.056; c.exhaust.midLength = 1.5; c.exhaust.midDia = 0.060;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.55; c.exhaust.mufflerDia = 0.125; c.exhaust.mufflerAbsorption = 0.42;
        c.exhaust.tailLength = 0.35; c.exhaust.tailDia = 0.065; c.exhaust.popRate = 10;
        c.boost = {"turbo", 1.20, 2500.0, 0.34, 1.0, 0.45, 0.76};
        c.flywheelInertia = 0.16; c.recipMass = 0.46; c.idleRpm = 750; c.redlineRpm = 7000; c.limiterRpm = 7200;
        c.burnDuration = 42;
        c.vehicle.mass = 1620; c.vehicle.gears = {3.79, 2.32, 1.62, 1.27, 1.00, 0.79}; c.vehicle.finalDrive = 3.54; c.vehicle.clutchTorque = 700;
        v.push_back(c);
    }
    {   // Cross-plane V8 5.7 L pushrod (GM LS1-like)
        EngineConfig c = carBase();
        c.name = "v8"; c.description = "5.7 L cross-plane V8, OHV 16v, true dual exhaust + H-pipe (GM LS1-like burble)";
        // firing order 1-8-7-2-6-5-4-3, odd cylinders on the left bank
        setCylinders(c, {-45, 45, -45, 45, -45, 45, -45, 45}, {0, 270, 630, 540, 450, 360, 180, 90}, {0, 1, 0, 1, 0, 1, 0, 1});
        c.bore = 0.099; c.stroke = 0.092; c.conrod = 0.154; c.compression = 10.25;
        c.valves = {1, 0.0508, 0.0127, 18, 58, 1, 0.0394, 0.0127, 60, 16, 0.60};
        c.intake.plenumVolume = 0.0055; c.intake.runnerLength = 0.40; c.intake.runnerDia = 0.046;
        c.intake.throttleDia = 0.078; c.intake.airboxVolume = 0.012; c.intake.snorkelLength = 0.40; c.intake.snorkelDia = 0.090;
        c.exhaust.headerLength = 0.70; c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0, 2, 4, 6}, {1, 3, 5, 7}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.063; c.exhaust.dual = true; c.exhaust.crossover = true;
        c.exhaust.crossoverDia = 0.063; c.exhaust.midLength = 1.4; c.exhaust.midDia = 0.063;
        c.exhaust.mufflerChambers = 2; c.exhaust.mufflerLength = 0.50; c.exhaust.mufflerDia = 0.125; c.exhaust.mufflerAbsorption = 0.25;
        c.exhaust.tailLength = 0.60; c.exhaust.tailDia = 0.063;
        c.flywheelInertia = 0.24; c.recipMass = 0.62; c.idleRpm = 650; c.redlineRpm = 6000; c.limiterRpm = 6200;
        c.burnDuration = 48; c.cyclicVariability = 0.06;
        c.vehicle.mass = 1550; c.vehicle.gears = {2.66, 1.78, 1.30, 1.0, 0.74, 0.50}; c.vehicle.finalDrive = 3.42; c.vehicle.clutchTorque = 650;
        c.sound.camTeeth = 0;
        v.push_back(c);
    }
    {   // Supercharged Cross-plane V8 6.2 L (Hellcat / ZL1-like Roots blower)
        EngineConfig c = carBase();
        c.name = "v8sc"; c.description = "6.2 L supercharged cross-plane V8, 0.85 bar Roots blower whine, dual + H-pipe (Hellcat-like)";
        setCylinders(c, {-45, 45, -45, 45, -45, 45, -45, 45}, {0, 270, 630, 540, 450, 360, 180, 90}, {0, 1, 0, 1, 0, 1, 0, 1});
        c.bore = 0.1039; c.stroke = 0.0909; c.conrod = 0.155; c.compression = 9.5;
        c.valves = {1, 0.0540, 0.0138, 18, 56, 1, 0.0419, 0.0135, 58, 16, 0.61};
        c.intake.plenumVolume = 0.0062; c.intake.runnerLength = 0.34; c.intake.runnerDia = 0.048;
        c.intake.throttleDia = 0.092; c.intake.airboxVolume = 0.014; c.intake.snorkelLength = 0.35; c.intake.snorkelDia = 0.100;
        c.exhaust.headerLength = 0.65; c.exhaust.headerDia = 0.046; c.exhaust.groups = {{0, 2, 4, 6}, {1, 3, 5, 7}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.068; c.exhaust.dual = true; c.exhaust.crossover = true;
        c.exhaust.crossoverDia = 0.065; c.exhaust.midLength = 1.4; c.exhaust.midDia = 0.070;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.48; c.exhaust.mufflerDia = 0.130; c.exhaust.mufflerAbsorption = 0.25;
        c.exhaust.tailLength = 0.55; c.exhaust.tailDia = 0.076;
        c.boost = {"supercharger", 0.85, 2000.0, 0.05, 1.35, 0.0, 0.68};
        c.flywheelInertia = 0.25; c.recipMass = 0.66; c.idleRpm = 680; c.redlineRpm = 6400; c.limiterRpm = 6600;
        c.burnDuration = 47; c.cyclicVariability = 0.055;
        c.vehicle.mass = 1950; c.vehicle.gears = {2.97, 2.10, 1.46, 1.00, 0.74, 0.50}; c.vehicle.finalDrive = 3.70; c.vehicle.clutchTorque = 1050;
        v.push_back(c);
    }
    {   // Flat-plane V8 4.5 L (Ferrari 458-like)
        EngineConfig c = carBase();
        c.name = "v8flat"; c.description = "4.5 L flat-plane V8, DOHC 32v, 9000 rpm screamer (Ferrari F136-like)";
        // firing order 1-5-3-7-4-8-2-6, cylinders 1-4 bank A, 5-8 bank B
        setCylinders(c, {-45, -45, -45, -45, 45, 45, 45, 45}, {0, 540, 180, 360, 90, 630, 270, 450}, {0, 0, 0, 0, 1, 1, 1, 1});
        c.bore = 0.094; c.stroke = 0.081; c.conrod = 0.145; c.compression = 12.5;
        c.valves = {2, 0.037, 0.0120, 25, 60, 2, 0.031, 0.0110, 55, 20, 0.62};
        c.intake.plenumVolume = 0.006; c.intake.runnerLength = 0.30; c.intake.runnerDia = 0.042;
        c.intake.throttleDia = 0.095; c.intake.airboxVolume = 0.012; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.090;
        c.exhaust.headerLength = 0.45; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 1, 2, 3}, {4, 5, 6, 7}};
        c.exhaust.collectorLength = 0.30; c.exhaust.collectorDia = 0.060; c.exhaust.dual = true;
        c.exhaust.midLength = 0.9; c.exhaust.midDia = 0.060;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.40; c.exhaust.mufflerDia = 0.14; c.exhaust.mufflerAbsorption = 0.3;
        c.exhaust.tailLength = 0.25; c.exhaust.tailDia = 0.075;
        c.exhaust.rasp = 1.25; c.exhaust.crackle = 0.45; c.exhaust.popRate = 10;
        c.flywheelInertia = 0.09; c.recipMass = 0.38; c.idleRpm = 1000; c.redlineRpm = 9000; c.limiterRpm = 9200;
        c.burnDuration = 38;
        c.vehicle.mass = 1500; c.vehicle.gears = {3.08, 2.19, 1.63, 1.29, 1.03, 0.84, 0.69}; c.vehicle.finalDrive = 4.44; c.vehicle.clutchTorque = 600;
        c.vehicle.quickshifter = true;
        v.push_back(c);
    }
    {   // 72-degree V10 5.2 L (LFA / R8-like even-fire 9000 rpm screamer)
        EngineConfig c = carBase();
        c.name = "v10"; c.description = "5.2 L 72-deg V10, DOHC 40v, ITBs, dual 5-into-1, 8800 rpm howl";
        setCylinders(c, {-36, -36, -36, -36, -36, 36, 36, 36, 36, 36},
                     {0, 288, 432, 576, 144, 72, 360, 504, 648, 216},
                     {0, 0, 0, 0, 0, 1, 1, 1, 1, 1});
        c.bore = 0.088; c.stroke = 0.085; c.conrod = 0.144; c.compression = 12.4;
        c.valves = {2, 0.035, 0.0115, 22, 56, 2, 0.030, 0.0108, 52, 18, 0.62};
        c.intake.itb = true; c.intake.throttleDia = 0.050; c.intake.runnerLength = 0.24; c.intake.runnerDia = 0.044;
        c.intake.airboxVolume = 0.014; c.intake.snorkelLength = 0.26; c.intake.snorkelDia = 0.095;
        c.exhaust.headerLength = 0.46; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 1, 2, 3, 4}, {5, 6, 7, 8, 9}};
        c.exhaust.collectorLength = 0.30; c.exhaust.collectorDia = 0.060; c.exhaust.dual = true; c.exhaust.crossover = true;
        c.exhaust.crossoverDia = 0.056; c.exhaust.midLength = 1.0; c.exhaust.midDia = 0.062;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.38; c.exhaust.mufflerDia = 0.125; c.exhaust.mufflerAbsorption = 0.30;
        c.exhaust.tailLength = 0.28; c.exhaust.tailDia = 0.068;
        c.exhaust.rasp = 1.25; c.exhaust.crackle = 0.50; c.exhaust.popRate = 12;
        c.flywheelInertia = 0.11; c.recipMass = 0.38; c.idleRpm = 900; c.redlineRpm = 8800; c.limiterRpm = 9050;
        c.burnDuration = 38;
        c.vehicle.mass = 1500; c.vehicle.gears = {3.13, 2.10, 1.52, 1.17, 0.94, 0.77, 0.63}; c.vehicle.finalDrive = 4.35; c.vehicle.clutchTorque = 700;
        c.vehicle.quickshifter = true;
        v.push_back(c);
    }
    {   // 65-degree V12 6.5 L (Ferrari F140-like)
        EngineConfig c = carBase();
        c.name = "v12"; c.description = "6.5 L 65-deg V12, DOHC 48v, 6-into-1 per bank (Ferrari F140-like)";
        // firing order 1-7-5-11-3-9-6-12-2-8-4-10, cylinders 1-6 bank A, 7-12 bank B
        std::vector<int> fo = {1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10};
        std::vector<double> fire(12), bank(12); std::vector<int> bk(12);
        for (int k = 0; k < 12; ++k) fire[fo[k] - 1] = 60.0 * k;
        for (int i = 0; i < 12; ++i) { bk[i] = i < 6 ? 0 : 1; bank[i] = i < 6 ? -32.5 : 32.5; }
        setCylinders(c, bank, fire, bk);
        c.bore = 0.094; c.stroke = 0.078; c.conrod = 0.145; c.compression = 13.5;
        c.valves = {2, 0.036, 0.0115, 25, 55, 2, 0.030, 0.0110, 50, 20, 0.62};
        c.intake.plenumVolume = 0.008; c.intake.runnerLength = 0.28; c.intake.runnerDia = 0.040;
        c.intake.throttleDia = 0.100; c.intake.airboxVolume = 0.014; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.100;
        c.exhaust.headerLength = 0.45; c.exhaust.headerDia = 0.038; c.exhaust.groups = {{0, 1, 2, 3, 4, 5}, {6, 7, 8, 9, 10, 11}};
        c.exhaust.collectorLength = 0.30; c.exhaust.collectorDia = 0.065; c.exhaust.dual = true; c.exhaust.crossover = true;
        c.exhaust.crossoverDia = 0.060; c.exhaust.midLength = 1.0; c.exhaust.midDia = 0.065;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.45; c.exhaust.mufflerDia = 0.15; c.exhaust.mufflerAbsorption = 0.35;
        c.exhaust.tailLength = 0.30; c.exhaust.tailDia = 0.075;
        c.exhaust.rasp = 1.20; c.exhaust.crackle = 0.35; c.exhaust.popRate = 8;
        c.flywheelInertia = 0.12; c.recipMass = 0.36; c.idleRpm = 950; c.redlineRpm = 8500; c.limiterRpm = 8700;
        c.burnDuration = 38;
        c.vehicle.mass = 1630; c.vehicle.gears = {3.08, 2.19, 1.63, 1.29, 1.03, 0.84, 0.69}; c.vehicle.finalDrive = 4.9; c.vehicle.clutchTorque = 800;
        c.vehicle.quickshifter = true;
        v.push_back(c);
    }
    {   // Twin-Rotor Rotary 1.3 L (13B peripheral-port brap + 9200 rpm scream)
        EngineConfig c = carBase();
        c.name = "rotary"; c.description = "1.3 L twin-rotor Wankel, peripheral port brap, 9200 rpm scream (13B-like)";
        c.rotary = true;
        // 2 rotors x 3 faces across 1080-deg eccentric cycle: rotor A (0,360,720), rotor B (180,540,900)
        setCylinders(c, {0, 0, 0, 0, 0, 0}, {0, 360, 720, 180, 540, 900}, {0, 0, 0, 1, 1, 1});
        // Each chamber Vd = 654 cc -> bore=94mm, stroke=94.2mm -> 6*654/3 = 1308 cc nominal
        c.bore = 0.094; c.stroke = 0.0942; c.conrod = 0.160; c.compression = 9.4;
        c.valves = {1, 0.044, 0.0110, 14, 52, 1, 0.042, 0.0110, 58, 12, 0.64};
        c.intake.plenumVolume = 0.0028; c.intake.runnerLength = 0.28; c.intake.runnerDia = 0.042;
        c.intake.throttleDia = 0.062; c.intake.airboxVolume = 0.008; c.intake.snorkelLength = 0.28; c.intake.snorkelDia = 0.068;
        c.exhaust.headerLength = 0.58; c.exhaust.headerDia = 0.048; c.exhaust.groups = {{0, 1, 2}, {3, 4, 5}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.065; c.exhaust.midLength = 1.5; c.exhaust.midDia = 0.070;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.36; c.exhaust.mufflerDia = 0.120; c.exhaust.mufflerAbsorption = 0.30;
        c.exhaust.tailLength = 0.35; c.exhaust.tailDia = 0.070;
        c.exhaust.rasp = 1.40; c.exhaust.crackle = 0.70; c.exhaust.popRate = 18; c.exhaust.valveTurbulence = 1.25;
        c.decelFuelCut = false; c.limiterSparkCut = true;
        c.flywheelInertia = 0.085; c.recipMass = 0.10; c.idleRpm = 1150; c.redlineRpm = 9200; c.limiterRpm = 9450;
        c.burnDuration = 58; c.cyclicVariability = 0.085;
        c.sound.mechGain = 0.5;
        c.vehicle.mass = 1220; c.vehicle.gears = {3.48, 2.02, 1.39, 1.00, 0.72}; c.vehicle.finalDrive = 4.10; c.vehicle.clutchTorque = 360;
        v.push_back(c);
    }

    // ---------------------------------------------------------------- bikes
    {   // Royal Enfield Bullet 500-like long-stroke air-cooled thumper
        EngineConfig c = bikeBase();
        c.name = "thumper500"; c.description = "499 cc air-cooled long-stroke single, OHV 2v, carb, peashooter (Royal Enfield Bullet 500-like)";
        setCylinders(c, {0}, {0});
        c.bore = 0.084; c.stroke = 0.090; c.conrod = 0.162; c.compression = 8.5;
        c.valves = {1, 0.040, 0.0085, 12, 52, 1, 0.034, 0.0080, 55, 18, 0.60};
        c.intake.throttleDia = 0.029; c.intake.runnerLength = 0.25; c.intake.runnerDia = 0.030;
        c.intake.airboxVolume = 0.004; c.intake.snorkelLength = 0.12; c.intake.snorkelDia = 0.032; c.intake.airTemp = 315;
        c.exhaust.headerLength = 0.95; c.exhaust.headerDia = 0.038; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.15; c.exhaust.collectorDia = 0.038;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.55; c.exhaust.mufflerDia = 0.075; c.exhaust.mufflerAbsorption = 0.25;
        c.exhaust.tailLength = 0.12; c.exhaust.tailDia = 0.030; c.exhaust.headerTemp = 850; c.exhaust.popRate = 25;
        c.exhaust.rasp = 1.15; c.exhaust.crackle = 0.35; c.exhaust.valveTurbulence = 1.2;
        c.flywheelInertia = 0.085; c.recipMass = 0.78;
        c.airCooled = true; c.carbureted = true; c.decelFuelCut = false; c.limiterSparkCut = true;
        c.idleRpm = 900; c.redlineRpm = 5500; c.limiterRpm = 5650;
        c.burnDuration = 58; c.cyclicVariability = 0.10;
        c.vehicle.mass = 270; c.vehicle.gears = {2.65, 1.77, 1.30, 1.04, 0.86}; c.vehicle.finalDrive = 5.44;
        c.vehicle.clutchTorque = 80; c.vehicle.quickshifter = false;
        c.sound.mechGain = 2.2; c.sound.finRinging = 1.0;
        v.push_back(c);
    }
    {   // Big-bore air-cooled high-compression single
        EngineConfig c = bikeBase();
        c.name = "thumper650"; c.description = "644 cc air-cooled high-compression single, SOHC 4v, 40 mm carb, free-flow can";
        setCylinders(c, {0}, {0});
        c.bore = 0.100; c.stroke = 0.082; c.conrod = 0.145; c.compression = 10.8;
        c.valves = {2, 0.037, 0.0095, 15, 50, 2, 0.031, 0.0090, 50, 15, 0.62};
        c.intake.throttleDia = 0.040; c.intake.runnerLength = 0.22; c.intake.runnerDia = 0.040;
        c.intake.airboxVolume = 0.006; c.intake.snorkelLength = 0.15; c.intake.snorkelDia = 0.045;
        c.exhaust.headerLength = 0.80; c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.15; c.exhaust.collectorDia = 0.045;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.45; c.exhaust.mufflerDia = 0.095; c.exhaust.mufflerAbsorption = 0.4;
        c.exhaust.tailLength = 0.10; c.exhaust.tailDia = 0.040; c.exhaust.popRate = 30;
        c.exhaust.rasp = 1.25; c.exhaust.crackle = 0.45; c.exhaust.valveTurbulence = 1.25;
        c.flywheelInertia = 0.055; c.recipMass = 0.68;
        c.airCooled = true; c.carbureted = true; c.decelFuelCut = false; c.limiterSparkCut = true;
        c.idleRpm = 1200; c.redlineRpm = 7000; c.limiterRpm = 7200;
        c.burnDuration = 50; c.cyclicVariability = 0.09;
        c.vehicle.mass = 230; c.vehicle.gears = {2.77, 1.87, 1.41, 1.15, 0.96}; c.vehicle.finalDrive = 6.2;
        c.vehicle.clutchTorque = 110; c.vehicle.quickshifter = false;
        c.sound.mechGain = 1.6; c.sound.finRinging = 0.9;
        v.push_back(c);
    }
    {   // KTM 690 LC4-like high-compression single
        EngineConfig c = bikeBase();
        c.name = "single690"; c.description = "693 cc liquid-cooled 12.6:1 single, SOHC 4v, EFI (KTM 690 LC4-like)";
        setCylinders(c, {0}, {0});
        c.bore = 0.105; c.stroke = 0.080; c.conrod = 0.145; c.compression = 12.6;
        c.valves = {2, 0.042, 0.0110, 20, 55, 2, 0.034, 0.0100, 50, 18, 0.62};
        c.intake.throttleDia = 0.050; c.intake.runnerLength = 0.30; c.intake.runnerDia = 0.046;
        c.intake.airboxVolume = 0.007; c.intake.snorkelLength = 0.20; c.intake.snorkelDia = 0.055;
        c.exhaust.headerLength = 0.85; c.exhaust.headerDia = 0.045; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.15; c.exhaust.collectorDia = 0.048;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.40; c.exhaust.mufflerDia = 0.11; c.exhaust.mufflerAbsorption = 0.5;
        c.exhaust.tailLength = 0.08; c.exhaust.tailDia = 0.042;
        c.flywheelInertia = 0.045; c.recipMass = 0.66;
        c.idleRpm = 1550; c.redlineRpm = 8500; c.limiterRpm = 8800;
        c.burnDuration = 45; c.cyclicVariability = 0.07;
        c.vehicle.mass = 230; c.vehicle.gears = {2.50, 1.75, 1.38, 1.13, 0.96, 0.84}; c.vehicle.finalDrive = 5.4; c.vehicle.clutchTorque = 120;
        c.sound.mechGain = 1.2;
        v.push_back(c);
    }
    {   // Two-Stroke Dirt Bike 250 cc (crankcase reed + tuned expansion chamber!)
        EngineConfig c = bikeBase();
        c.name = "2t250"; c.description = "249 cc two-stroke dirt bike, reed valve & tuned expansion chamber (CR250/YZ250-like)";
        c.twoStroke = true;
        setCylinders(c, {0}, {0});
        c.bore = 0.0664; c.stroke = 0.072; c.conrod = 0.125; c.compression = 9.0;
        // EVO = 86 BBDC (opens at 94 deg, closes 266 deg); transfer ports 62 BBDC (118..242 deg)
        c.valves = {2, 0.032, 0.0110, 62, 62, 1, 0.044, 0.0120, 86, 86, 0.70};
        c.intake.throttleDia = 0.038; c.intake.runnerLength = 0.14; c.intake.runnerDia = 0.036;
        c.intake.airboxVolume = 0.0035; c.intake.snorkelLength = 0.14; c.intake.snorkelDia = 0.044;
        c.exhaust.headerLength = 0.22; c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.20; c.exhaust.collectorDia = 0.056;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.28; c.exhaust.mufflerDia = 0.050; c.exhaust.mufflerAbsorption = 0.35;
        c.exhaust.tailLength = 0.06; c.exhaust.tailDia = 0.030; c.exhaust.headerTemp = 820; c.exhaust.tailTemp = 520;
        c.exhaust.rasp = 1.25; c.exhaust.crackle = 0.25; c.exhaust.popRate = 12; c.exhaust.valveTurbulence = 1.15;
        c.flywheelInertia = 0.014; c.recipMass = 0.28;
        c.carbureted = true; c.decelFuelCut = false; c.limiterSparkCut = true;
        c.idleRpm = 1700; c.redlineRpm = 9200; c.limiterRpm = 9500;
        c.burnDuration = 42; c.cyclicVariability = 0.11;
        c.vehicle.mass = 185; c.vehicle.gears = {2.15, 1.65, 1.32, 1.08, 0.89}; c.vehicle.finalDrive = 5.4;
        c.vehicle.clutchTorque = 95; c.vehicle.quickshifter = false;
        c.sound.mechGain = 1.3;
        v.push_back(c);
    }
    {   // 270-degree crank parallel twin (Yamaha CP2-like)
        EngineConfig c = bikeBase();
        c.name = "twin270"; c.description = "689 cc 270-deg crank parallel twin, DOHC 8v, 2-into-1 (Yamaha CP2-like)";
        setCylinders(c, {0, 0}, {0, 270});
        c.bore = 0.080; c.stroke = 0.0686; c.conrod = 0.120; c.compression = 11.5;
        c.valves = {2, 0.031, 0.0085, 20, 50, 2, 0.025, 0.0080, 45, 15, 0.62};
        c.intake.throttleDia = 0.038; c.intake.runnerLength = 0.22; c.intake.runnerDia = 0.036;
        c.intake.airboxVolume = 0.009; c.intake.snorkelLength = 0.15; c.intake.snorkelDia = 0.045;
        c.exhaust.headerLength = 0.60; c.exhaust.headerDia = 0.038; c.exhaust.groups = {{0, 1}};
        c.exhaust.collectorLength = 0.20; c.exhaust.collectorDia = 0.045; c.exhaust.midLength = 0.30; c.exhaust.midDia = 0.045;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.40; c.exhaust.mufflerDia = 0.14; c.exhaust.mufflerAbsorption = 0.5;
        c.exhaust.tailLength = 0.12; c.exhaust.tailDia = 0.042; c.exhaust.popRate = 10;
        c.flywheelInertia = 0.040; c.recipMass = 0.36; c.idleRpm = 1250; c.redlineRpm = 10000; c.limiterRpm = 10300;
        c.burnDuration = 40;
        c.vehicle.gears = {2.846, 2.125, 1.632, 1.300, 1.091, 0.964}; c.vehicle.finalDrive = 5.17;
        v.push_back(c);
    }
    {   // 90-degree V3 750 cc bike/race engine (2-front/1-rear, shared outer pin)
        EngineConfig c = bikeBase();
        c.name = "v3"; c.description = "748 cc 90-deg V3, DOHC 12v, shared-pin crank (0-180-450 uneven triple), 3-into-1";
        // Front bank (-45): cyl 1 (pin 315) & cyl 3 (pin 135); rear bank (+45): cyl 2 (shares pin 315).
        setCylinders(c, {-45, 45, -45}, {0, 450, 180}, {0, 1, 0});
        c.bore = 0.076; c.stroke = 0.055; c.conrod = 0.104; c.compression = 12.2;
        c.valves = {2, 0.030, 0.0092, 22, 50, 2, 0.0245, 0.0085, 45, 15, 0.62};
        c.intake.throttleDia = 0.042; c.intake.runnerLength = 0.17; c.intake.runnerDia = 0.038;
        c.intake.airboxVolume = 0.008; c.intake.snorkelLength = 0.20; c.intake.snorkelDia = 0.052;
        c.exhaust.headerLength = 0.55; c.exhaust.headerDia = 0.037; c.exhaust.groups = {{0, 1, 2}};
        c.exhaust.collectorLength = 0.22; c.exhaust.collectorDia = 0.048; c.exhaust.midLength = 0.20; c.exhaust.midDia = 0.048;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.36; c.exhaust.mufflerDia = 0.11; c.exhaust.mufflerAbsorption = 0.4;
        c.exhaust.tailLength = 0.08; c.exhaust.tailDia = 0.045; c.exhaust.popRate = 10;
        c.flywheelInertia = 0.032; c.recipMass = 0.27; c.idleRpm = 1200; c.redlineRpm = 12000; c.limiterRpm = 12300;
        c.burnDuration = 39;
        c.vehicle.gears = {2.58, 1.94, 1.56, 1.33, 1.18, 1.07}; c.vehicle.finalDrive = 4.55;
        v.push_back(c);
    }
    {   // 45-degree air-cooled V-twin (Harley-Davidson-like)
        EngineConfig c = bikeBase();
        c.name = "vtwin45"; c.description = "1746 cc 45-deg air-cooled V-twin, single crankpin (0-405), shotgun pipes (Harley-Davidson-like)";
        // Shared crankpin at 337.5 deg: cyl 1 (-22.5) fires 0, cyl 2 (+22.5) fires 405 -> 405-315 intervals
        setCylinders(c, {-22.5, 22.5}, {0, 405}, {0, 1});
        c.bore = 0.100; c.stroke = 0.1111; c.conrod = 0.189; c.compression = 10.0;
        c.valves = {1, 0.0495, 0.0127, 15, 35, 1, 0.0406, 0.0127, 50, 10, 0.60};
        c.intake.itb = false; c.intake.throttleDia = 0.055; c.intake.throttleBodyLength = 0.10; c.intake.plenumVolume = 0.0005;
        c.intake.runnerLength = 0.15; c.intake.runnerDia = 0.045;
        c.intake.airboxVolume = 0.003; c.intake.snorkelLength = 0.08; c.intake.snorkelDia = 0.060;
        c.exhaust.headerLength = 0.90; c.exhaust.headerDia = 0.045; c.exhaust.groups = {{0}, {1}}; c.exhaust.dual = true;
        c.exhaust.collectorLength = 0.10; c.exhaust.collectorDia = 0.045;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.55; c.exhaust.mufflerDia = 0.10; c.exhaust.mufflerAbsorption = 0.3;
        c.exhaust.tailLength = 0.08; c.exhaust.tailDia = 0.045; c.exhaust.popRate = 20;
        c.flywheelInertia = 0.22; c.recipMass = 1.0;
        c.airCooled = true; c.decelFuelCut = false;
        c.idleRpm = 850; c.redlineRpm = 5500; c.limiterRpm = 5650;
        c.burnDuration = 55; c.cyclicVariability = 0.08;
        c.vehicle.mass = 400; c.vehicle.gears = {3.34, 2.31, 1.72, 1.39, 1.16, 1.0}; c.vehicle.finalDrive = 3.2;
        c.vehicle.clutchTorque = 220; c.vehicle.quickshifter = false;
        c.sound.mechGain = 1.8; c.sound.finRinging = 1.0;
        v.push_back(c);
    }
    {   // 90-degree L-twin (Ducati Testastretta-like)
        EngineConfig c = bikeBase();
        c.name = "ltwin"; c.description = "1198 cc 90-deg L-twin, single crankpin (0-450), desmo 8v, 2-into-1 (Ducati Testastretta-like)";
        // Shared crankpin at 315 deg: cyl 1 (-45) fires 0, cyl 2 (+45) fires 450 -> 450-270 intervals
        setCylinders(c, {-45, 45}, {0, 450}, {0, 1});
        c.bore = 0.106; c.stroke = 0.0679; c.conrod = 0.124; c.compression = 12.5;
        c.valves = {2, 0.042, 0.0115, 20, 55, 2, 0.034, 0.0100, 50, 18, 0.62};
        c.intake.throttleDia = 0.056; c.intake.runnerLength = 0.20; c.intake.runnerDia = 0.050;
        c.intake.airboxVolume = 0.009; c.intake.snorkelLength = 0.20; c.intake.snorkelDia = 0.060;
        c.exhaust.headerLength = 0.65; c.exhaust.headerDia = 0.045; c.exhaust.groups = {{0, 1}};
        c.exhaust.collectorLength = 0.20; c.exhaust.collectorDia = 0.055; c.exhaust.midLength = 0.20; c.exhaust.midDia = 0.055;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.35; c.exhaust.mufflerDia = 0.13; c.exhaust.mufflerAbsorption = 0.4;
        c.exhaust.tailLength = 0.10; c.exhaust.tailDia = 0.050; c.exhaust.popRate = 12;
        c.flywheelInertia = 0.050; c.recipMass = 0.55; c.idleRpm = 1300; c.redlineRpm = 10500; c.limiterRpm = 10700;
        c.burnDuration = 42; c.cyclicVariability = 0.07;
        c.vehicle.mass = 260; c.vehicle.gears = {2.47, 1.76, 1.35, 1.09, 0.96, 0.88}; c.vehicle.finalDrive = 4.65;
        c.sound.mechGain = 1.5;   // dry clutch rattle / desmo valvetrain
        v.push_back(c);
    }
    {   // Inline-3 sport bike (Yamaha CP3-like)
        EngineConfig c = bikeBase();
        c.name = "i3bike"; c.description = "890 cc inline-3, DOHC 12v, 3-into-1 (Yamaha CP3-like)";
        setCylinders(c, {0, 0, 0}, {0, 240, 480});
        c.bore = 0.078; c.stroke = 0.0621; c.conrod = 0.107; c.compression = 11.5;
        c.valves = {2, 0.031, 0.0090, 25, 50, 2, 0.025, 0.0085, 45, 15, 0.62};
        c.intake.throttleDia = 0.041; c.intake.runnerLength = 0.18; c.intake.runnerDia = 0.038;
        c.intake.airboxVolume = 0.009; c.intake.snorkelLength = 0.20; c.intake.snorkelDia = 0.050;
        c.exhaust.headerLength = 0.60; c.exhaust.headerDia = 0.038; c.exhaust.groups = {{0, 1, 2}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.050; c.exhaust.midLength = 0.20; c.exhaust.midDia = 0.050;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.40; c.exhaust.mufflerDia = 0.15; c.exhaust.mufflerAbsorption = 0.45;
        c.exhaust.tailLength = 0.10; c.exhaust.tailDia = 0.045; c.exhaust.popRate = 10;
        c.flywheelInertia = 0.035; c.recipMass = 0.30; c.idleRpm = 1100; c.redlineRpm = 11000; c.limiterRpm = 11250;
        c.burnDuration = 40;
        c.vehicle.gears = {2.667, 2.000, 1.619, 1.381, 1.216, 1.067}; c.vehicle.finalDrive = 4.5;
        v.push_back(c);
    }
    {   // Flat-plane inline-4 superbike (Honda CBR1000RR-like)
        EngineConfig c = bikeBase();
        c.name = "i4bike"; c.description = "999 cc flat-plane inline-4 superbike, 13k rpm, 4-2-1 (Honda CBR1000RR-like)";
        setCylinders(c, {0, 0, 0, 0}, {0, 180, 540, 360});             // firing order 1-2-4-3
        c.bore = 0.076; c.stroke = 0.0551; c.conrod = 0.1055; c.compression = 13.0;
        c.valves = {2, 0.0305, 0.0095, 25, 50, 2, 0.0245, 0.0085, 45, 15, 0.62};
        c.intake.throttleDia = 0.048; c.intake.runnerLength = 0.14; c.intake.runnerDia = 0.040;
        c.intake.airboxVolume = 0.010; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.070;
        c.exhaust.headerLength = 0.55; c.exhaust.headerDia = 0.035; c.exhaust.groups = {{0, 3}, {1, 2}};
        c.exhaust.collectorLength = 0.35; c.exhaust.collectorDia = 0.042; c.exhaust.midLength = 0.30; c.exhaust.midDia = 0.052;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.35; c.exhaust.mufflerDia = 0.11; c.exhaust.mufflerAbsorption = 0.45;
        c.exhaust.tailLength = 0.05; c.exhaust.tailDia = 0.050;
        c.flywheelInertia = 0.028; c.recipMass = 0.26; c.idleRpm = 1300; c.redlineRpm = 13000; c.limiterRpm = 13300;
        c.burnDuration = 38;
        c.vehicle.gears = {2.286, 1.778, 1.500, 1.333, 1.214, 1.138}; c.vehicle.finalDrive = 4.51;
        v.push_back(c);
    }
    {   // Cross-plane inline-4 (Yamaha R1-like)
        EngineConfig c = bikeBase();
        c.name = "i4cp"; c.description = "998 cc cross-plane inline-4, 270-180-90-180 firing (Yamaha R1-like)";
        setCylinders(c, {0, 0, 0, 0}, {0, 450, 270, 540});             // firing order 1-3-2-4
        c.bore = 0.079; c.stroke = 0.0509; c.conrod = 0.100; c.compression = 13.0;
        c.valves = {2, 0.033, 0.0095, 25, 50, 2, 0.0265, 0.0085, 45, 15, 0.62};
        c.intake.throttleDia = 0.045; c.intake.runnerLength = 0.14; c.intake.runnerDia = 0.040;
        c.intake.airboxVolume = 0.010; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.070;
        c.exhaust.headerLength = 0.55; c.exhaust.headerDia = 0.036; c.exhaust.groups = {{0, 3}, {1, 2}};
        c.exhaust.collectorLength = 0.35; c.exhaust.collectorDia = 0.044; c.exhaust.midLength = 0.30; c.exhaust.midDia = 0.052;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.35; c.exhaust.mufflerDia = 0.11; c.exhaust.mufflerAbsorption = 0.45;
        c.exhaust.tailLength = 0.05; c.exhaust.tailDia = 0.050;
        c.flywheelInertia = 0.032; c.recipMass = 0.27; c.idleRpm = 1300; c.redlineRpm = 13500; c.limiterRpm = 14000;
        c.burnDuration = 38;
        c.vehicle.gears = {2.533, 2.063, 1.762, 1.522, 1.364, 1.269}; c.vehicle.finalDrive = 4.1;
        v.push_back(c);
    }
    {   // 90-degree V4 superbike, twin-pulse (Ducati Desmosedici Stradale-like)
        EngineConfig c = bikeBase();
        c.name = "v4bike"; c.description = "1103 cc 90-deg V4, 70-deg offset pins, twin-pulse 0-90-290-380 firing (Ducati Panigale V4-like)";
        setCylinders(c, {-45, 45, -45, 45}, {0, 90, 290, 380}, {0, 1, 0, 1});
        c.bore = 0.081; c.stroke = 0.0535; c.conrod = 0.100; c.compression = 14.0;
        c.valves = {2, 0.034, 0.0110, 30, 55, 2, 0.0275, 0.0100, 50, 20, 0.62};
        c.intake.throttleDia = 0.052; c.intake.runnerLength = 0.15; c.intake.runnerDia = 0.046;
        c.intake.airboxVolume = 0.010; c.intake.snorkelLength = 0.30; c.intake.snorkelDia = 0.070;
        c.exhaust.headerLength = 0.50; c.exhaust.headerDia = 0.038; c.exhaust.groups = {{0, 2}, {1, 3}};
        c.exhaust.collectorLength = 0.25; c.exhaust.collectorDia = 0.048; c.exhaust.midLength = 0.20; c.exhaust.midDia = 0.055;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.30; c.exhaust.mufflerDia = 0.12; c.exhaust.mufflerAbsorption = 0.4;
        c.exhaust.tailLength = 0.05; c.exhaust.tailDia = 0.055; c.exhaust.popRate = 12;
        c.exhaust.rasp = 1.30; c.exhaust.crackle = 0.50;
        c.flywheelInertia = 0.030; c.recipMass = 0.28; c.idleRpm = 1300; c.redlineRpm = 14000; c.limiterRpm = 14500;
        c.burnDuration = 38;
        c.vehicle.gears = {2.40, 2.00, 1.737, 1.524, 1.381, 1.273}; c.vehicle.finalDrive = 4.2;
        v.push_back(c);
    }
    for (auto& c : v) finalizeConfig(c);
    return v;
}

} // namespace

const std::vector<EngineConfig>& presets() {
    static const std::vector<EngineConfig> p = build();
    return p;
}

bool getPreset(const std::string& name, EngineConfig& out) {
    for (auto& c : presets()) if (c.name == name) { out = c; return true; }
    // a few friendly aliases
    static const std::pair<const char*, const char*> alias[] = {
        {"inline3", "i3"}, {"inline4", "i4"}, {"crossplane", "v8"},
        {"flatplane", "v8flat"}, {"thumper", "thumper500"}, {"single", "thumper500"}, {"harley", "vtwin45"},
        {"ducati", "ltwin"}, {"boxer", "boxer4"}, {"triple", "i3bike"}, {"superbike", "i4bike"}, {"r1", "i4cp"},
        {"panigale", "v4bike"}, {"turbo", "i4turbo"}, {"evo", "i4turbo"}, {"hellcat", "v8sc"}, {"supercharged", "v8sc"},
        {"quattro", "i5turbo"}, {"i5", "i5turbo"}, {"porsche", "flat6"}, {"911", "flat6"},
        {"2jz", "i6turbo"}, {"supra", "i6turbo"}, {"i6", "i6turbo"}, {"2stroke", "2t250"}, {"dirtbike", "2t250"},
        {"rx7", "rotary"}, {"13b", "rotary"}, {"wankel", "rotary"},
    };
    for (auto& a : alias) if (name == a.first) return getPreset(a.second, out);
    return false;
}

} // namespace ss
