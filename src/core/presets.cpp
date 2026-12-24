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

    // ---------------------------------------------------------------- bikes (real-world factory specs)
    {   // Royal Enfield Classic 350 (J-series, 349 cc)
        // Factory: 72.0 x 85.8 mm, 9.5:1 CR, 20.2 bhp (15.1 kW) @ 6100 rpm, 27.0 Nm @ 4000 rpm, 195 kg kerb
        EngineConfig c = bikeBase();
        c.name = "classic350";
        c.description = "349 cc air/oil-cooled long-stroke single, SOHC 2v, 32 mm EFI, peashooter (RE Classic 350)";
        setCylinders(c, {0}, {0});
        c.bore = 0.0720; c.stroke = 0.0858; c.conrod = 0.142; c.compression = 9.5;
        c.valves = {1, 0.0365, 0.0090, 12, 48, 1, 0.0315, 0.0085, 48, 12, 0.62};
        c.intake.throttleDia = 0.032; c.intake.runnerLength = 0.22; c.intake.runnerDia = 0.033;
        c.intake.airboxVolume = 0.0045; c.intake.snorkelLength = 0.14; c.intake.snorkelDia = 0.036; c.intake.airTemp = 315;
        c.exhaust.headerLength = 0.78; c.exhaust.headerDia = 0.035; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.14; c.exhaust.collectorDia = 0.037;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.56; c.exhaust.mufflerDia = 0.088; c.exhaust.mufflerAbsorption = 0.36;
        c.exhaust.tailLength = 0.12; c.exhaust.tailDia = 0.034; c.exhaust.headerTemp = 840; c.exhaust.popRate = 10;
        c.exhaust.rasp = 0.85; c.exhaust.crackle = 0.18; c.exhaust.valveTurbulence = 1.10;
        c.flywheelInertia = 0.068; c.recipMass = 0.48;
        c.airCooled = true; c.carbureted = false; c.decelFuelCut = false; c.limiterSparkCut = false;
        c.idleRpm = 1050; c.redlineRpm = 6500; c.limiterRpm = 6850;
        c.burnDuration = 50; c.cyclicVariability = 0.075;
        c.vehicle.mass = 270; c.vehicle.wheelRadius = 0.315; c.vehicle.cdA = 0.60;
        c.vehicle.gears = {2.615, 1.706, 1.300, 1.040, 0.875}; c.vehicle.finalDrive = 6.476; // 2.313 pri * 2.800 fin
        c.vehicle.clutchTorque = 75; c.vehicle.quickshifter = false;
        c.sound.mechGain = 1.65; c.sound.finRinging = 0.85;
        v.push_back(c);
    }
    {   // Triumph Speed 400 / Scrambler 400 X (TR-series, 398 cc)
        // Factory: 89.0 x 64.0 mm, 12.0:1 CR, 39.5 bhp (29.4 kW) @ 8000 rpm, 37.5 Nm @ 6500 rpm, 179 kg kerb
        EngineConfig c = bikeBase();
        c.name = "speed400";
        c.description = "398 cc liquid-cooled single, DOHC 4v, Bosch RBW EFI (Triumph Speed 400 / Scrambler 400 X)";
        setCylinders(c, {0}, {0});
        c.bore = 0.0890; c.stroke = 0.0640; c.conrod = 0.108; c.compression = 12.0;
        c.valves = {2, 0.0355, 0.0098, 16, 50, 2, 0.0295, 0.0092, 48, 14, 0.64};
        c.intake.throttleDia = 0.044; c.intake.runnerLength = 0.165; c.intake.runnerDia = 0.043;
        c.intake.airboxVolume = 0.0065; c.intake.snorkelLength = 0.14; c.intake.snorkelDia = 0.050;
        c.exhaust.headerLength = 0.52; c.exhaust.headerDia = 0.042; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.14; c.exhaust.collectorDia = 0.046;
        c.exhaust.mufflerChambers = 2; c.exhaust.mufflerLength = 0.44; c.exhaust.mufflerDia = 0.104; c.exhaust.mufflerAbsorption = 0.34;
        c.exhaust.tailLength = 0.08; c.exhaust.tailDia = 0.042; c.exhaust.popRate = 10;
        c.exhaust.rasp = 0.95; c.exhaust.crackle = 0.22; c.exhaust.valveTurbulence = 1.0;
        c.flywheelInertia = 0.036; c.recipMass = 0.44;
        c.airCooled = false; c.decelFuelCut = true; c.limiterSparkCut = true;
        c.idleRpm = 1400; c.redlineRpm = 9500; c.limiterRpm = 9800;
        c.burnDuration = 41; c.cyclicVariability = 0.055;
        c.vehicle.mass = 254; c.vehicle.wheelRadius = 0.298; c.vehicle.cdA = 0.52;
        c.vehicle.gears = {2.833, 1.933, 1.421, 1.143, 0.957, 0.840}; c.vehicle.finalDrive = 8.139; // 2.839 pri * 2.867 fin
        c.vehicle.clutchTorque = 100; c.vehicle.quickshifter = false;
        c.sound.mechGain = 1.15;
        v.push_back(c);
    }
    {   // KTM 390 Duke (2024+ LC4c, 399 cc)
        // Factory: 89.0 x 64.0 mm, 12.6:1 CR, 45 bhp (33.5 kW) @ 8500 rpm, 39.0 Nm @ 7000 rpm, 165 kg kerb
        EngineConfig c = bikeBase();
        c.name = "duke390";
        c.description = "399 cc liquid-cooled LC4c single, DOHC 4v, 46 mm RBW EFI, quickshifter (2024+ KTM 390 Duke)";
        setCylinders(c, {0}, {0});
        c.bore = 0.0890; c.stroke = 0.0640; c.conrod = 0.106; c.compression = 12.6;
        c.valves = {2, 0.0375, 0.0110, 20, 56, 2, 0.0315, 0.0102, 54, 18, 0.66};
        c.intake.throttleDia = 0.046; c.intake.runnerLength = 0.18; c.intake.runnerDia = 0.046;
        c.intake.airboxVolume = 0.0070; c.intake.snorkelLength = 0.14; c.intake.snorkelDia = 0.054;
        c.exhaust.headerLength = 0.45; c.exhaust.headerDia = 0.044; c.exhaust.groups = {{0}};
        c.exhaust.collectorLength = 0.14; c.exhaust.collectorDia = 0.048;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.34; c.exhaust.mufflerDia = 0.112; c.exhaust.mufflerAbsorption = 0.34;
        c.exhaust.tailLength = 0.06; c.exhaust.tailDia = 0.044; c.exhaust.popRate = 14;
        c.exhaust.rasp = 1.15; c.exhaust.crackle = 0.40; c.exhaust.valveTurbulence = 1.10;
        c.flywheelInertia = 0.028; c.recipMass = 0.41;
        c.airCooled = false; c.decelFuelCut = false; c.limiterSparkCut = true;
        c.idleRpm = 1500; c.redlineRpm = 10000; c.limiterRpm = 10400;
        c.burnDuration = 38; c.cyclicVariability = 0.060;
        c.vehicle.mass = 240; c.vehicle.wheelRadius = 0.298; c.vehicle.cdA = 0.49;
        c.vehicle.gears = {2.667, 1.857, 1.421, 1.143, 0.957, 0.840}; c.vehicle.finalDrive = 8.190; // 2.667 pri * 3.071 fin
        c.vehicle.clutchTorque = 110; c.vehicle.quickshifter = true;
        c.sound.mechGain = 1.25;
        v.push_back(c);
    }
    {   // Royal Enfield Continental GT 650 (648 cc 270-deg parallel twin)
        // Factory: 78.0 x 67.8 mm, 9.5:1 CR, 47.0 bhp (34.9 kW) @ 7250 rpm, 52.3 Nm @ 5150 rpm, 212 kg kerb
        EngineConfig c = bikeBase();
        c.name = "gt650";
        c.description = "648 cc air/oil-cooled 270-deg parallel twin, SOHC 8v, dual 34 mm EFI (RE Continental GT 650)";
        setCylinders(c, {0, 0}, {0, 270});
        c.bore = 0.0780; c.stroke = 0.0678; c.conrod = 0.115; c.compression = 9.5;
        c.valves = {2, 0.0295, 0.0086, 14, 48, 2, 0.0250, 0.0080, 46, 12, 0.61};
        c.intake.throttleDia = 0.034; c.intake.runnerLength = 0.21; c.intake.runnerDia = 0.035;
        c.intake.airboxVolume = 0.0075; c.intake.snorkelLength = 0.16; c.intake.snorkelDia = 0.050;
        c.exhaust.headerLength = 0.68; c.exhaust.headerDia = 0.036; c.exhaust.groups = {{0}, {1}};
        c.exhaust.dual = true; c.exhaust.crossover = true; c.exhaust.crossoverLength = 0.18; c.exhaust.crossoverDia = 0.030;
        c.exhaust.collectorLength = 0.14; c.exhaust.collectorDia = 0.039;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.50; c.exhaust.mufflerDia = 0.098; c.exhaust.mufflerAbsorption = 0.34;
        c.exhaust.tailLength = 0.10; c.exhaust.tailDia = 0.039; c.exhaust.popRate = 12;
        c.exhaust.rasp = 0.95; c.exhaust.crackle = 0.30; c.exhaust.valveTurbulence = 1.05;
        c.flywheelInertia = 0.052; c.recipMass = 0.38;
        c.airCooled = true; c.decelFuelCut = false; c.limiterSparkCut = true;
        c.idleRpm = 1200; c.redlineRpm = 7400; c.limiterRpm = 7650;
        c.burnDuration = 45; c.cyclicVariability = 0.065;
        c.vehicle.mass = 287; c.vehicle.wheelRadius = 0.310; c.vehicle.cdA = 0.48;
        c.vehicle.gears = {2.615, 1.813, 1.429, 1.190, 1.040, 0.962}; c.vehicle.finalDrive = 5.195; // 2.051 pri * 2.533 fin
        c.vehicle.clutchTorque = 135; c.vehicle.quickshifter = false;
        c.sound.mechGain = 1.45; c.sound.finRinging = 0.75;
        v.push_back(c);
    }
    {   // Triumph Street Triple 765 RS (2023+, 765 cc inline-3)
        // Factory: 78.0 x 53.4 mm, 13.25:1 CR, 128.2 bhp (130 PS) @ 12000 rpm, 80.0 Nm @ 9500 rpm, 188 kg kerb
        EngineConfig c = bikeBase();
        c.name = "street765";
        c.description = "765 cc liquid-cooled 120-deg inline-3, DOHC 12v, 13.25:1, quickshifter (Triumph Street Triple 765 RS)";
        setCylinders(c, {0, 0, 0}, {0, 240, 480});
        c.bore = 0.0780; c.stroke = 0.0534; c.conrod = 0.098; c.compression = 13.25;
        c.valves = {2, 0.0330, 0.0108, 22, 56, 2, 0.0275, 0.0100, 52, 16, 0.70};
        c.intake.throttleDia = 0.046; c.intake.runnerLength = 0.145; c.intake.runnerDia = 0.045;
        c.intake.airboxVolume = 0.0110; c.intake.snorkelLength = 0.14; c.intake.snorkelDia = 0.072;
        c.exhaust.headerLength = 0.52; c.exhaust.headerDia = 0.040; c.exhaust.groups = {{0, 1, 2}};
        c.exhaust.collectorLength = 0.18; c.exhaust.collectorDia = 0.054; c.exhaust.midLength = 0.16; c.exhaust.midDia = 0.056;
        c.exhaust.mufflerChambers = 1; c.exhaust.mufflerLength = 0.34; c.exhaust.mufflerDia = 0.118; c.exhaust.mufflerAbsorption = 0.36;
        c.exhaust.tailLength = 0.07; c.exhaust.tailDia = 0.050; c.exhaust.popRate = 14;
        c.exhaust.rasp = 1.22; c.exhaust.crackle = 0.42; c.exhaust.valveTurbulence = 1.05;
        c.flywheelInertia = 0.026; c.recipMass = 0.25; c.frictionScale = 0.72; // DLC finger followers & Nikasil low-friction Moto2 build
        c.airCooled = false; c.decelFuelCut = true; c.limiterSparkCut = true;
        c.idleRpm = 1300; c.redlineRpm = 12400; c.limiterRpm = 12650;
        c.burnDuration = 35; c.cyclicVariability = 0.045;
        c.vehicle.mass = 263; c.vehicle.wheelRadius = 0.306; c.vehicle.cdA = 0.46;
        c.vehicle.gears = {2.313, 1.857, 1.565, 1.286, 1.107, 0.967}; c.vehicle.finalDrive = 5.933; // 1.854 pri * 3.200 fin
        c.vehicle.clutchTorque = 180; c.vehicle.quickshifter = true;
        c.sound.mechGain = 1.15; c.sound.primaryTeeth = 41; // signature Triumph 76/41 primary gear whistle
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
    // friendly aliases
    static const std::pair<const char*, const char*> alias[] = {
        {"inline3", "i3"}, {"inline4", "i4"}, {"crossplane", "v8"}, {"flatplane", "v8flat"},
        {"boxer", "boxer4"}, {"turbo", "i4turbo"}, {"evo", "i4turbo"}, {"hellcat", "v8sc"}, {"supercharged", "v8sc"},
        {"quattro", "i5turbo"}, {"i5", "i5turbo"}, {"porsche", "flat6"}, {"911", "flat6"},
        {"2jz", "i6turbo"}, {"supra", "i6turbo"}, {"i6", "i6turbo"},
        {"rx7", "rotary"}, {"13b", "rotary"}, {"wankel", "rotary"},
        // motorcycles
        {"re350", "classic350"}, {"classic", "classic350"}, {"thumper", "classic350"}, {"350", "classic350"},
        {"scrambler400", "speed400"}, {"triumph400", "speed400"}, {"tr400", "speed400"}, {"400", "speed400"},
        {"ktm390", "duke390"}, {"390duke", "duke390"}, {"lc4c", "duke390"}, {"390", "duke390"},
        {"re650", "gt650"}, {"interceptor650", "gt650"}, {"int650", "gt650"}, {"continental650", "gt650"}, {"650", "gt650"},
        {"triple765", "street765"}, {"765rs", "street765"}, {"str765", "street765"}, {"triple", "street765"}, {"765", "street765"},
    };
    for (auto& a : alias) if (name == a.first) return getPreset(a.second, out);
    return false;
}

} // namespace ss
