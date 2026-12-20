// Standalone ES module for AudioWorklet and the offline listening test. All
// events run on the audio clock, including individual exhaust pops.
// No allocations, messages or Web Audio node creation inside the sample loop.

// Transparent through normal driving, with headroom for coincident peaks.
function limit(value) {
  const peak = Math.abs(value);
  return peak <= 0.65 ? value : Math.sign(value) * (0.65 + 0.32 * clip((peak - 0.65) / 0.32));
}

const unit = (x) => Math.max(0, Math.min(1, x));
const tau = Math.PI * 2;
const decay = (rate, seconds) => Math.exp(-1 / (seconds * rate));
const clip = (x) => x / (1 + Math.abs(x));

// Each row is a de-pitched section of the exhaust recording (see credits.txt).
// The horizontal axis is crank angle. All 24 rows have 36 firings,
// with their strongest low orders aligned for coherent throttle/RPM sweeps.
const resolution = 192;
const rowLength = 36 * resolution;
const rows = 24;
class Exhaust {
  constructor(pcm, pitch, model, induction) {
    this.samples = Float32Array.from(new Int16Array(pcm), (x) => x / 32768);
    this.intake =
      induction?.byteLength === 12 * rowLength * 2
        ? Float32Array.from(new Int16Array(induction), (x) => x / 32768)
        : null;
    this.position = 0;
    // Move between different cycles of the *same* take without pitch
    // modulation. Jump only whole four-stroke cycles, fade at identical
    // crank angles, preserve the phase and intake/exhaust relationship.
    this.offsetA = this.offsetB = this.mix = this.elapsed = 0;
    // The V8 uses four-firing half cycles in this 36-event recording.
    // Its full eight-event bank sequence runs separately in Powertrain.
    this.cycle = (['r34', '911', 'nsx', 'golf', 'r35'].includes(model) ? 6 : 4) * resolution;
    this.until = 6;
    this.seed = 9221;
    this.port = this.idle = 0;
    this.split = ['wrx', 'r34', '911', 'shelby', 'r35'].includes(model) ? 0.5 : 1;
    this.division = model === 'wrx' ? 0.6 : model === 'r34' ? 0.43 : 0.55;
    this.runner = 0;
    this.travel = model === 'wrx' ? 1.47 : model === 'r34' ? 0.85 : 1.05;
    this.pitch = pitch;
    // Unequal header lengths change the arrival times at the collector.
    // Tabulate the delay once so the read heads stay continuous at wrap.
    this.offset = new Float32Array(rowLength + 1);
    const stagger = model === 'wrx' ? 0.153 : model === '911' ? 0.073 : model === 'golf' ? 0.074 : 0;
    const period = model === 'wrx' ? 4 : 6;
    for (let i = 0; i < rowLength; i++)
      this.offset[i] = stagger * resolution * Math.sin((tau * i) / (resolution * period));
  }

  interpolate(row, a, b, t, pcm = this.samples) {
    const i = Math.min(rows - 2, row | 0);
    const blend = row - i;
    const first = i * rowLength,
      second = first + rowLength;
    const low = pcm[first + a] * (1 - t) + pcm[first + b] * t;
    if (!blend) return low;
    const high = pcm[second + a] * (1 - t) + pcm[second + b] * t;
    return low + (high - low) * blend;
  }

  grain(row, a, t, pcm, ratio = 1) {
    let b = a + this.offsetB * ratio;
    if (b >= rowLength) b -= rowLength;
    const next = this.interpolate(row, b, b + 1 === rowLength ? 0 : b + 1, t, pcm);
    if (this.mix >= 1) return next;
    let i = a + this.offsetA * ratio;
    if (i >= rowLength) i -= rowLength;
    const old = this.interpolate(row, i, i + 1 === rowLength ? 0 : i + 1, t, pcm);
    // The coherent part of a cycle adds linearly, the turbulent residue
    // adds in power. Compensate only the latter at the splice.
    return (old + (next - old) * this.mix) * (1 + 0.22 * this.mix * (1 - this.mix));
  }

  read(advance, rev, throttle) {
    this.position += advance * resolution;
    if (this.position >= rowLength) this.position -= rowLength;
    this.elapsed += advance;
    if (this.elapsed >= this.until) {
      this.elapsed -= this.until;
      this.seed = (Math.imul(1664525, this.seed) + 1013904223) >>> 0;
      this.offsetA = this.offsetB;
      const choices = rowLength / this.cycle - 1;
      this.offsetB = (this.offsetA + this.cycle * (1 + ((this.seed >>> 9) % choices))) % rowLength;
      this.until = 5 + (this.seed & 7);
    }
    const f = Math.min(1, this.elapsed * 0.4);
    this.mix = f * f * (3 - 2 * f);
    const tick = this.position | 0;
    const offset = this.offset[tick] + (this.offset[tick + 1] - this.offset[tick]) * (this.position - tick);
    const head = this.position - offset;
    const a = head | 0;
    const t = head - a;
    // Interpolate along both RPM and load while pitch stays locked to
    // cylinder count. The last seven rows are closed-throttle deceleration.
    const row = Math.max(0, Math.min(16, ((rev - 0.16) * 14.8) / this.pitch + 3.4 * throttle));
    const coastRow = 17 + Math.max(0, Math.min(6, (rev - 0.14) * 7));
    const on = throttle > 0.0001 ? this.grain(row, a, t, this.samples) : 0;
    const off = throttle < 0.9999 ? this.grain(coastRow, a, t, this.samples) : 0;
    if (this.intake) {
      // Twin-scroll / divided headers carry alternating pressure pulses.
      // The second reading runs at half firing rate on these layouts.
      this.runner += advance * resolution * this.split;
      if (this.runner >= rowLength) this.runner -= rowLength;
      const j = this.runner | 0;
      const body = Math.max(0, Math.min(10, 14.2 * rev * this.travel + 2 * throttle - 5.4));
      this.port = this.grain(body, j, this.runner - j, this.intake, this.split);
      // Both banks breathe through the same plenum. Retain the full firing
      // order above the divided intake note, especially at large openings.
      if (this.split < 1) {
        const shared = this.grain(body, a, t, this.intake);
        this.port = this.port * this.division + shared * (1.1 - this.division + 0.15 * throttle);
      }
      // Last row is an independent exhaust idle, always at full firing rate.
      if (rev < 0.27) this.idle = this.grain(11, a, t, this.intake);
    }
    return off + (on - off) * throttle;
  }
}

// Impulse response of a damped air column. Keeping these frequencies fixed
// as the crank accelerates lets different engine orders cross the same peaks.
class Resonance {
  constructor(rate, hz, seconds) {
    const r = decay(rate, seconds),
      angle = (tau * hz) / rate;
    this.a = 2 * Math.cos(angle) * r;
    this.b = -r * r;
    this.scale = Math.sin(angle);
    this.y = this.last = 0;
  }
  tick(impulse) {
    const sample = impulse * this.scale + this.a * this.y + this.b * this.last;
    this.last = this.y;
    this.y = sample;
    return sample;
  }
}

// Per-event weighting follows the firing sequence. The profiles are
// synthesized approximations of different engine layouts.
const voices = {
  'i30-n-2021': {
    order: [1, 0.82, 0.96, 0.74],
    pitch: 1.048,
    turbo: 1.05,
    rasp: 1.07,
    bank: 0.2,
    fire: 1.16,
    inlet: 1.06,
    exhaust: 1.01,
    flutter: 0.51,
  },
  shelby: {
    order: [1, 0.8, 0.87, 0.69, 1, 0.9, 0.81, 0.77],
    // Cross-plane V8. Each bank has two successive beats and a long pause.
    banks: [-1, 1, -1, -1, 1, -1, 1, 1],
    pitch: 0.79, turbo: 0, rasp: 0.78, bank: 1.07, fire: 1.02, inlet: 1.12, exhaust: 0.89,
  },
  r35: {
    order: [1, 0.95, 0.93, 0.8, 0.98, 0.9],
    pitch: 1.31, turbo: 1.16, rasp: 1.24, bank: 0.55, fire: 1.23, flutter: 0.65, inlet: 1.13, exhaust: 0.83,
  },
  s14: {
    order: [1, 0.76, 0.81, 0.69],
    pitch: 0.934,
    turbo: 1.21,
    rasp: 0.91,
    bank: 0.24,
    fire: 1.02,
    inlet: 0.95,
    exhaust: 1.07,
    flutter: 0.74,
  },
  mx5: {
    order: [1, 0.92, 0.98, 0.89],
    pitch: 1.21,
    turbo: 0,
    rasp: 1.16,
    bank: 0.07,
    fire: 0.48,
    inlet: 1.26,
    exhaust: 0.88,
  },
  jimny: {
    order: [1, 0.81, 0.94, 0.73],
    pitch: 1.16,
    turbo: 0,
    rasp: 1.21,
    bank: 0.12,
    fire: 0.55,
    inlet: 1.37,
    exhaust: 0.84,
  },
  hatch: { order: [1, 0.66, 0.9, 0.57], pitch: 1, turbo: 1, rasp: 1, bank: 0.28, fire: 1.08, flutter: 0.42 },
  'elantra-n': {
    order: [1, 0.88, 0.95, 0.83],
    pitch: 0.91,
    turbo: 1,
    rasp: 0.88,
    bank: 0.11,
    fire: 0.97,
    flutter: 0.3,
  },
  wrx: {
    order: [1, 0.66, 0.96, 0.82],
    pitch: 0.846,
    turbo: 1.18,
    rasp: 1.12,
    bank: 0.68,
    fire: 0.88,
    flutter: 0.78,
    inlet: 1.06,
    exhaust: 1.06,
  },
  golf: {
    order: [1, 0.71, 0.87, 0.96, 0.79, 0.92],
    pitch: 0.944,
    turbo: 0,
    rasp: 0.86,
    bank: 0.88,
    fire: 0.56,
    inlet: 1.2,
    exhaust: 0.92,
  },
  nsx: { order: [1, 0.87, 0.97, 0.84, 0.91, 0.79], pitch: 1.35, turbo: 0, rasp: 1.4, bank: 0.08, fire: 0.5 },
  r34: {
    order: [1, 0.88, 0.97, 0.9, 1, 0.92],
    pitch: 1.18,
    turbo: 1.22,
    rasp: 0.8,
    bank: 0.46,
    fire: 0.91,
    flutter: 1,
    inlet: 1.43,
    exhaust: 0.71,
  },
  911: {
    order: [1, 0.73, 0.98, 0.77, 0.97, 0.74],
    pitch: 1.26,
    turbo: 0,
    rasp: 1.32,
    bank: 0.64,
    fire: 0.78,
    inlet: 0.69,
  },
  // Twin rotor, two evenly spaced working strokes per shaft revolution.
  rx7: {
    order: [1, 0.81, 1, 0.79],
    pitch: 1.48,
    turbo: 1.14,
    rasp: 1.48,
    bank: 0.18,
    fire: 1.11,
    flutter: 0.82,
    exhaust: 0.75,
  },
};

// Tailpipe return paths in milliseconds, collector reflection, high-order
// transmission and differential outlet width. These describe sound design,
// not manufacturer measurements. The chamber responds to the actual bank
// and firing pulses, so its resonances stay fixed as engine speed sweeps.
const pipework = {
  hatch: [5.6, 8.7, 0.49, 0.88, 0.63],
  'i30-n-2021': [5.1, 8.1, 0.42, 0.97, 0.79],
  'elantra-n': [6.4, 9.1, 0.38, 0.81, 0.7],
  shelby: [7.9, 12.8, 0.61, 0.76, 0.93],
  r35: [3.2, 4.7, 0.45, 1.16, 0.31],
  s14: [6.7, 10.4, 0.55, 0.86, 0.15],
  mx5: [4.4, 6.4, 0.34, 1.18, 0.14],
  jimny: [4.9, 6.9, 0.28, 0.77, 0.16],
  wrx: [7.3, 11.8, 0.63, 0.89, 0.82],
  golf: [6.9, 10.5, 0.46, 0.83, 0.43],
  nsx: [3.45, 5.8, 0.31, 1.09, 0.87],
  r34: [6.2, 9.8, 0.47, 0.93, 0.27],
  911: [3.8, 5.5, 0.56, 1.17, 0.96],
  rx7: [4.1, 7.5, 0.36, 1.22, 0.38],
};

class Silencer {
  constructor(rate, model) {
    const [a, b, reflection, edge, width] = Object.hasOwn(pipework, model) ? pipework[model] : pipework.hatch;
    this.primary = new Float32Array(Math.round(a * rate * 0.001));
    this.returnPath = new Float32Array(Math.round(b * rate * 0.001));
    this.a = this.b = this.body = this.side = this.mid = this.damping = 0;
    this.reflection = reflection;
    this.edge = edge;
    this.width = width;
    this.loss = 1 - decay(rate, 1 / (tau * 1670 * edge));
    this.low = 1 - decay(rate, 1 / (tau * 231));
  }
  tick(x, valve, effort) {
    // Two lossy reflections with opposite signs at the perforated core
    // and outlet. Their timing controls where the note swells and dips.
    const a = this.primary[this.a],
      b = this.returnPath[this.b];
    this.damping += (a - this.damping) * this.loss;
    this.primary[this.a] = x - 0.35 * this.damping + 0.19 * b;
    this.returnPath[this.b] = this.damping - 0.27 * b;
    if (++this.a === this.primary.length) this.a = 0;
    if (++this.b === this.returnPath.length) this.b = 0;
    const reflected = this.reflection * (b * 0.65 - this.damping);
    this.body += (x + reflected - this.body) * this.low;
    this.mid += (x - this.mid) * this.loss;
    // Keep bass centred. Separate only the shorter, brighter wavefronts.
    this.side = this.width * (a - this.damping) * (0.18 + 0.24 * valve);
    const bright = (x - this.mid) * this.edge;
    return (
      this.mid +
      bright * (0.38 + 0.96 * valve) +
      reflected * (0.88 - 0.43 * valve) +
      this.body * (0.11 + 0.25 * effort)
    );
  }
  reset() {
    this.primary.fill(0);
    this.returnPath.fill(0);
    this.body = this.side = this.mid = this.damping = 0;
  }
}

export class Powertrain {
  constructor(rate, model = 'hatch', electric = false, pcm, induction) {
    this.rate = rate;
    this.noiseScale = Math.sqrt(48000 / rate);
    this.electric = electric;
    const profile = Object.hasOwn(voices, model) ? voices[model] : voices.hatch;
    const { order, pitch, turbo, rasp } = profile;
    this.silencer = new Silencer(rate, model);
    this.exhaustMode = this.modeTarget = 1;
    this.gear = 1;
    this.mesh = this.meshHz = this.meshLevel = 0;
    this.arch = new Resonance(rate, 1050, 0.0022);
    this.liner = new Resonance(rate, 3110, 0.00094);
    this.debrisSeed = 47279;
    this.grit = this.tyrePan = this.nextStone = this.ring = this.pan = 0;
    this.valveTravel = 1 - decay(rate, 0.086);
    this.valveOpen = this.hot = 0;
    this.heatTime = 1 - decay(rate, 0.46);
    this.coolTime = 1 - decay(rate, 2.2);
    this.cutStrength = this.cutLength = this.shot = this.stumble = this.chargeUp = 0;
    this.chargeDecay = decay(rate, 0.066);
    this.stumbleDecay = decay(rate, 0.0062);
    this.lash = new Resonance(rate, 2165 * pitch, 0.0007);
    this.casting = new Resonance(rate, 836 * pitch, 0.0016);
    this.lip = new Resonance(rate, 2860 * pitch, 0.00042);
    this.kick = new Resonance(rate, 93 * pitch, 0.017);
    this.rattle = new Resonance(rate, 358 * pitch, 0.0038);
    this.jetHP = this.bleed = this.reportTilt = 0;
    this.rotary = model === 'rx7';
    this.highCam = model === 'nsx';
    this.lifted = false;
    this.camBlend = 0;
    this.camTime = 1 - decay(rate, 0.016);
    this.shortPort = this.highCam ? new Resonance(rate, 1590, 0.0015) : null;
    // One pair of WRX primaries reaches the collector later. A fixed
    // time delay gives wider crank-angle separation as the revs climb.
    this.longHeader = model === 'wrx' ? new Float32Array(Math.round(rate * 0.00255)) : null;
    this.headerIndex = 0;
    this.headerBody = this.longHeader ? new Resonance(rate, 158, 0.0062) : null;
    this.banks = profile.banks;
    this.bankGain = profile.bank;
    this.fireGain = profile.fire;
    this.flutterDepth = profile.flutter ?? 0;
    this.bank = new Resonance(rate, 104 * pitch, 0.0051);
    this.primary = new Resonance(rate, 240 * pitch, 0.0028);
    this.bell = new Resonance(rate, 1150 * pitch, 0.002);
    this.snarl = new Resonance(rate, 735 * pitch, 0.0016);
    this.charge = this.front = this.frontTarget = this.afterfire = 0;
    this.relief = this.flutterPhase = this.spin = this.blip = this.limiter = 0;
    this.rotor = this.bark = this.bangLP = 0;
    this.bangFilter = 1 - decay(rate, 0.000081);
    this.chargeTime = 1 - decay(rate, 0.18);
    this.barkDecay = decay(rate, 0.015);
    this.shockTime = this.shockStep = this.shock = this.ringTime = 0;
    this.bellows = this.diffuser = 0;
    this.pipeNote = new Resonance(rate, 192 * pitch, 0.009);
    this.seat = new Resonance(rate, 847 * pitch, 0.0023);
    // Reflected first pressure wave reaches the tip again after a trip
    // through the rear can. Reflect the transient, never the entire mix.
    this.can = new Float32Array(Math.round((rate * 0.0084) / pitch));
    this.canIndex = 0;
    this.diffuseTime = 1 - decay(rate, 0.000125);
    this.wheelTime = 1 - decay(rate, 0.149);
    this.crackle = new Resonance(rate, 610 * pitch, 0.0016);
    this.scatter = new Resonance(rate, 2400, 0.00045);
    this.order = order;
    this.turbo = turbo;
    this.rasp = rasp;
    this.exhaust =
      pcm?.byteLength === rows * rowLength * 2 && !electric ? new Exhaust(pcm, pitch, model, induction) : null;
    this.aperture = 0;
    this.inletGain = profile.inlet ?? 0.93;
    this.exhaustGain = profile.exhaust ?? 0.95;
    this.airDelay = new Float32Array(Math.round((0.011 * rate) / pitch));
    this.airIndex = 0;
    this.chamber = new Resonance(rate, 119 * pitch, 0.012);
    this.collector = new Resonance(rate, 314 * pitch, 0.004);
    this.portLP = this.puff = 0;
    this.portBass = this.exhaustBass = 0;
    this.portCorner = 1 - decay(rate, 1 / (tau * 215 * pitch));
    this.canCorner = 1 - decay(rate, 1 / (tau * 375 * pitch));
    this.flow = this.flutterAir = this.residual = 0;
    this.refill = this.clutch = this.miss = 0;
    this.fillTime = 1 - decay(rate, 0.041);
    this.emptyTime = decay(rate, 0.36);
    this.clutchTime = decay(rate, 0.064);
    this.burble = new Resonance(rate, 142 * pitch, 0.008);
    this.box = new Resonance(rate, 475 * pitch, 0.0025);
    this.edge = new Resonance(rate, 1850 * pitch, 0.00048);
    this.caseAir = new Resonance(rate, 170 * pitch, 0.0044);
    this.diffusion = 1 - decay(rate, 0.00028);
    this.ventWhine = new Resonance(rate, 1560 * pitch, 0.0018);
    this.pipePitch = pitch;
    this.blast = this.gate = 0;
    this.downstroke = 1 - decay(rate, 0.0018);
    this.bodyDecay = decay(rate, 0.031);
    this.open = 1 - decay(rate, 0.058);
    this.frontRotor = this.regen = this.motorAir = 0;
    this.toPhase = order.length / (120 * rate);
    this.bass = new Resonance(rate, 98 * pitch, 0.0062);
    this.body = new Resonance(rate, 172 * pitch, 0.0037);
    this.airbox = new Resonance(rate, 285 * pitch, 0.005);
    this.duct = new Resonance(rate, 566 * pitch, 0.0022);
    this.pipe = new Resonance(rate, 326 * pitch, 0.0034);
    this.valve = new Resonance(rate, 641 * pitch, 0.0019);
    this.inlet = new Resonance(rate, 976 * pitch, 0.0013);
    this.crack = new Resonance(rate, 1460, 0.0009);
    this.case = new Resonance(rate, 82, 0.026);
    this.airDecay = decay(rate, 0.0023);
    this.popDecay = decay(rate, 0.007);
    this.lowpass = 1 - decay(rate, 0.00013);
    this.highpass = 1 - decay(rate, 0.006);
    this.follow = 1 - decay(rate, 0.014);
    this.throttle = 1 - decay(rate, 0.007);
    this.grow = 1 - decay(rate, 0.22);
    this.vent = 1 - decay(rate, 0.065);
    // Two pressure returns from the silencer and the collector, in seconds.
    this.pipeDelay = new Float32Array(Math.round((rate * 0.0053) / pitch));
    this.manifoldDelay = new Float32Array(Math.round((rate * 0.00189) / pitch));
    this.surge = 1 - decay(rate, 0.00185);
    this.airHP = 1 - decay(rate, 0.000225);
    this.idle = 1 - decay(rate, 0.045);
    this.hunt = this.swing = this.tail = this.bypass = 0;
    this.seed = 351527;
    this.rpm = this.targetRPM = 900;
    this.load = this.targetLoad = this.speed = this.targetSpeed = this.brake = 0;
    this.cylinder = this.phase = this.cut = this.flutter = this.crankJitter = 0;
    this.air = this.pop = this.boost = this.whistle = this.overrun = this.nextPop = this.level = 0;
    this.pipeIndex = this.runnerIndex = this.dc = this.noiseLP = this.noisePrev = this.smoothed = 0;
    this.shiftPop = false;
  }

  random() {
    let x = this.seed;
    x ^= x << 13;
    x ^= x >>> 17;
    x ^= x << 5;
    this.seed = x;
    return x / 2147483648;
  }

  reset() {
    // A respawn is a discontinuity. Drop energy stored in the exhaust,
    // including delayed reflections and resonators, before accepting pedal.
    this.overrun = this.nextPop = this.afterfire = this.residual = this.miss = this.shot = 0;
    this.cut = this.blip = this.refill = this.clutch = this.flutter = this.limiter = this.relief = 0;
    this.hot = this.charge = this.boost = this.spin = this.swing = this.valveOpen = this.flow = 0;
    this.shock = this.pop = this.ringTime = this.bark = this.puff = this.blast = this.diffuser = 0;
    this.stumble = this.chargeUp = this.bleed = this.jetHP = this.bangLP = 0;
    this.aperture = this.load = this.targetLoad;
    this.rpm = this.targetRPM;
    this.mesh = this.meshHz = this.meshLevel = 0;
    this.nextStone = this.ring = this.pan = 0;
    this.dc = this.smoothed = this.bellows = this.exhaustBass = this.portBass = this.portLP = 0;
    this.shiftPop = false;
    this.exhaustMode = this.modeTarget;
    this.camBlend = this.air = this.tail = this.hunt = this.regen = this.motorAir = 0;
    this.lifted = false;
    this.speed = this.targetSpeed;
    this.can.fill(0);
    this.pipeDelay.fill(0);
    this.manifoldDelay.fill(0);
    this.airDelay.fill(0);
    this.longHeader?.fill(0);
    this.silencer.reset();
    for (const part of Object.values(this)) if (part instanceof Resonance) part.y = part.last = 0;
  }

  // exhaust: 0 Street, 1 Sport, 2 Track. shiftStrength is the pedal/load
  // *before* torque interruption. Old senders can rely on manifold pressure.
  control({
    rpm = this.targetRPM,
    load = this.targetLoad,
    speed = this.targetSpeed,
    brake = 0,
    shift,
    lift,
    down,
    front = false,
    cutTime = 0.08,
    shiftStrength,
    exhaust,
    gear,
    grit = 0,
    tyrePan = 0,
    reset = false,
  }) {
    this.frontTarget = +front;
    this.targetRPM = rpm;
    this.targetSpeed = speed;
    this.targetLoad = load;
    this.brake = brake;
    this.grit = grit;
    this.tyrePan = tyrePan;
    if (Number.isFinite(gear)) this.gear = gear;
    if (Number.isFinite(exhaust)) this.modeTarget = Math.max(0, Math.min(2, exhaust));
    if (!this.modeTarget) this.afterfire = 0;
    if (reset) this.reset();
    if (this.electric || reset) return;
    const heat = 0.35 * this.hot + 0.65 * this.charge;
    const rpmFactor = unit((this.rpm - 1950) / 3650);
    if (shift || lift || down) this.shot = 0;
    if (down) {
      this.blip = 0.158;
      this.cut = this.refill = 0;
      this.shiftPop = false;
      this.nextPop = 0.17 + 0.011 * this.random();
      this.level = 0.4 + 0.22 * heat;
      this.overrun = this.rpm > 2500 ? (this.modeTarget > 1.5 ? 3 : 2) : 0;
    } else if (shift || lift) {
      this.relief = Math.max(this.boost, this.spin);
      this.flutter = 1;
      this.flutterPhase = 0;
      this.shiftPop = !!shift;
      this.blip = this.overrun = this.residual = 0;
      if (shift) {
        this.cut = this.cutLength = Math.max(0.04, Math.min(0.14, cutTime));
        const pedal = Number.isFinite(shiftStrength)
          ? unit(shiftStrength)
          : unit(Math.max(this.load, this.charge));
        this.cutStrength = this.level = (0.53 * heat + 0.47 * pedal) * (0.14 + 0.86 * rpmFactor);
        this.refill = pedal * (0.38 + 0.62 * this.charge);
        // A quiet, early short shift should feel mechanical. A hot cut
        // lets fuel collect for one dense report and smaller follow-ups.
        if (this.level > 0.26 && pedal > 0.2 && this.charge > 0.16) {
          this.overrun = 1;
          if (this.level > 0.51 && this.modeTarget > 0.25) this.overrun++;
          if (this.level > 0.78 && this.modeTarget > 0.25 && this.random() < this.modeTarget - 0.89)
            this.overrun++;
          this.nextPop = 0.017 + 0.004 * this.random();
        }
      } else if (this.rpm > 2850 && heat > 0.1) {
        this.level = unit(0.82 * heat + 0.18 * rpmFactor);
        this.residual = this.level * this.fireGain * (0.55 + 0.45 * this.modeTarget);
        this.overrun = Math.ceil(
          (1.25 + this.level * 3.2 + this.random()) * this.fireGain * (0.4 + 0.6 * this.modeTarget),
        );
        this.nextPop = 0.076 + 0.033 * this.random();
      }
    }
  }

  // A hot collector can double-fire, then run lean and skip several
  // cycles. Time each event on the sample clock in firing intervals.
  afterburn(dt, rev) {
    if (!this.overrun) return 0;
    if ((!this.shiftPop && (this.targetLoad > 0.32 || rev < 0.29)) || (this.shiftPop && !this.cut)) {
      this.overrun = 0;
      return 0;
    }
    this.nextPop -= dt;
    if (this.nextPop > 0) return 0;
    this.overrun--;
    const n = this.shot++;
    const mode = this.modeTarget;
    const shape = this.shiftPop
      ? n === 0
        ? 1.19
        : n === 1
          ? 0.74
          : 0.44
      : (0.89 / (1 + 0.37 * n)) * (n % 3 === 1 ? 1.17 : 0.89);
    const random = 1 + this.random() * (this.shiftPop ? 0.15 : 0.37);
    const strength = Math.min(
      1.46,
      this.fireGain *
        shape *
        (0.12 + 0.93 * this.level) *
        random *
        (0.35 + 0.65 * Math.min(1, mode) + 0.22 * Math.max(0, mode - 1)),
    );
    if (!this.shiftPop && this.modeTarget > 0) this.afterfire = Math.max(this.afterfire, Math.min(1, strength));
    this.pop = strength;
    this.bark = Math.max(this.bark, strength);
    this.puff = strength;
    this.shockTime = 0;
    this.shock = strength;
    this.ringTime = Math.round(this.rate * 0.18);
    this.reportTilt = 0.8 + 0.26 * this.random() + 0.18 * mode;
    this.shockStep = (dt * this.pipePitch) / (0.00125 + 0.00136 * strength + 0.00039 * this.random());
    const spacing = 120 / (this.order.length * this.rpm);
    if (this.shiftPop) {
      this.nextPop = Math.max(0.012, spacing * (3.9 + 1.32 * this.random()));
      if (this.nextPop > this.cut - 0.004) this.overrun = 0;
    } else {
      const pair = n % 2 === 0 && this.random() > 0.03;
      this.nextPop = pair
        ? 0.022 + 0.008 * this.random()
        : Math.min(0.25, spacing * (12 + 3 * n + 6 * this.random()) + 0.024);
    }
    return strength;
  }

  // The initial compression reverses into suction as the jet exits. Keep
  // the pulse area balanced and its duration independent of the sample
  // rate. Stop processing the can once the echoes have fallen below -100 dB.
  report(burst) {
    if (this.ringTime <= 0) return 0;
    this.ringTime--;
    let wavefront = 0;
    if (this.shock > 0) {
      const q = this.shockTime;
      wavefront = this.shock * (1 - 2 * q) * Math.min(1, q * 28, (1 - q) * 28);
      this.shockTime += this.shockStep;
      if (this.shockTime >= 1) this.shock = 0;
    }
    this.diffuser += (this.can[this.canIndex] - this.diffuser) * this.diffuseTime;
    this.can[this.canIndex] = wavefront - this.diffuser * 0.41;
    if (++this.canIndex === this.can.length) this.canIndex = 0;
    const blast = wavefront - this.diffuser * 0.63;
    return blast * 1.45 + this.pipeNote.tick(burst) * 0.46 + this.seat.tick(burst) * 0.52;
  }

  motor(left, right) {
    const dt = 1 / this.rate;
    const scale = this.noiseScale;
    for (let i = 0; i < left.length; i++) {
      this.speed += (this.targetSpeed - this.speed) * this.follow;
      this.load += (this.targetLoad - this.load) * this.throttle;
      this.aperture += (this.load - this.aperture) * this.open;
      this.regen += (this.brake - this.regen) * this.follow;
      const speed = Math.abs(this.speed),
        moving = Math.min(1, speed * 0.35);
      const ramp = Math.min(1, speed / 53),
        torque = this.load + this.regen * 0.39;
      // The two motors beat against each other with a slight difference
      // in reduction ratio. Regen brings the higher gear orders forward.
      this.phase = (this.phase + (24 + speed * 2.65) * dt) % 1;
      this.frontRotor = (this.frontRotor + (24 + speed * 2.73) * dt) % 1;
      const rear = tau * this.phase,
        front = tau * this.frontRotor;
      const gear = Math.sin(rear * 7 + 0.55 * Math.sin(rear));
      const whine = gear * (0.003 + 0.014 * torque + 0.016 * this.regen);
      const noise = this.random() * scale;
      const low = this.bass.tick(noise) * 0.019 + this.body.tick(noise) * 0.008;
      const rush = this.duct.tick(noise) * 0.006 + this.inlet.tick(noise) * 0.005;
      const onset = Math.max(0, this.load - this.aperture);
      const thrust = clip((0.22 + torque * 1.15 + onset) * (low + rush * (0.3 + ramp + 0.35 * gear))) * 0.75;
      // The front reduction gear adds a wider, higher note as torque
      // transfers under acceleration and regenerative braking.
      this.motorAir += (noise - this.motorAir) * this.lowpass;
      const swirl =
        (this.motorAir * 0.34 + Math.sin(front * 3) * 0.18 + Math.sin(rear * 4) * 0.12) *
        (0.012 + torque * 0.086 + 0.11 * onset + this.regen * 0.031);
      const drive = Math.sin(rear) * (0.025 + torque * 0.086 + onset * 0.059);
      const axle = Math.sin(front * 2) * (0.012 + torque * 0.019);
      left[i] = moving * (thrust + drive + 1.45 * axle + whine + 0.57 * swirl);
      right[i] = moving * (thrust + drive + 0.55 * axle + 1.3 * whine + 1.35 * swirl);
    }
  }

  // Sparse strikes, spaced by distance rather than frame count. The wheel
  // arch rings longer than its liner. Keep the random stream independent
  // of combustion so a loose surface never changes the firing sequence.
  debris(left, right) {
    const travel = this.grit * Math.min(62, Math.abs(this.targetSpeed)) / this.rate;
    const power = 0.042 + 0.067 * unit(Math.abs(this.targetSpeed) / 43);
    for (let i = 0; i < left.length; i++) {
      let stone = 0;
      if (travel && (this.nextStone -= travel) <= 0) {
        const seed = (Math.imul(this.debrisSeed, 1664525) + 1013904223) >>> 0;
        this.debrisSeed = seed;
        const chance = (seed & 4095) / 4096;
        this.nextStone += 0.19 + 4.2 * chance * chance;
        this.pan = (seed >>> 24) / 128 < 1 + this.tyrePan ? 0.76 : -0.76;
        stone = power * (0.18 + 0.82 * ((seed >>> 12) & 4095) / 4096);
        this.ring = this.rate * 0.024;
      }
      if (this.ring > 0) {
        this.ring--;
        const ping = this.arch.tick(stone) + this.liner.tick(stone * 0.68);
        left[i] = limit(left[i] + (1 - this.pan) * ping);
        right[i] = limit(right[i] + (1 + this.pan) * ping);
      }
    }
  }

  render(left, right) {
    if (this.electric) {
      this.motor(left, right);
      if (this.grit || this.ring > 0) this.debris(left, right);
      return;
    }
    const dt = 1 / this.rate;
    const reverse = this.gear < 0;
    const teeth = reverse ? 94 : 43 - 3.35 * this.gear;
    const shaft = Math.abs(this.targetSpeed);
    const hz = Math.min(2700, shaft * teeth * this.pipePitch);
    const coupled = this.gear ? unit(shaft * 0.24) : 0;
    for (let i = 0; i < left.length; i++) {
      const revMatch = this.blip > 0 ? Math.sin((Math.PI * this.blip) / 0.158) : 0;
      this.blip = Math.max(0, this.blip - dt);
      this.cut = Math.max(0, this.cut - dt);
      // Torque returns as the new gear engages. Decay the extra charge
      // rather than repeating the throttle attack throughout the gear.
      if (!this.cut && this.refill) {
        this.clutch = this.refill;
        this.chargeUp = this.refill * this.cutStrength;
        this.refill = 0;
      }
      this.clutch *= this.clutchTime;
      // Hysteresis at redline avoids a stationary, buzzing engine note.
      if (this.targetRPM < 6930 || this.targetLoad < 0.3) this.limiter = 0;
      else if (this.targetRPM > 7020 && this.limiter <= 0) this.limiter = 0.126 + this.random() * 0.008;
      this.limiter = Math.max(0, this.limiter - dt);
      const limiting = this.limiter > 0.086;
      const demand = limiting
        ? 0.15
        : this.cut
          ? 0.015
          : Math.max(this.targetLoad, Math.min(0.98, 1.45 * revMatch));
      this.load += (demand - this.load) * this.throttle;
      this.rpm += (this.targetRPM + 725 * revMatch - (limiting ? 320 : 0) - this.rpm) * this.follow;
      this.front += (this.frontTarget - this.front) * this.open;
      const load = this.load,
        rev = this.rpm / 7100;
      this.charge += (load * Math.min(1, rev * 1.46) - this.charge) * this.chargeTime;
      // Heat accumulates across gears. A valved exhaust stays damped
      // at cruise and opens into the upper orders under sustained load.
      const targetHeat = load * unit(rev * 1.37);
      this.hot += (targetHeat - this.hot) * (targetHeat > this.hot ? this.heatTime : this.coolTime);
      this.exhaustMode += (this.modeTarget - this.exhaustMode) * this.valveTravel;
      const mode = this.exhaustMode;
      const effort = load * unit(0.39 + 0.64 * rev + 0.024 * (this.gear - 2));
      this.valveOpen +=
        (unit(0.03 + 0.24 * mode + effort * (0.28 + 0.32 * mode)) - this.valveOpen) * this.valveTravel;
      const valveLift = this.valveOpen;
      this.chargeUp *= this.chargeDecay;
      this.stumble *= this.stumbleDecay;
      const noise = this.random();
      const breath = (this.noiseLP += (noise - this.noiseLP) * this.lowpass);

      let spark = 0;
      let bank = 0;
      let burble = 0;
      this.residual *= this.emptyTime;
      this.bleed *= this.bodyDecay;
      if (this.targetLoad > 0.3 || rev < 0.3) this.residual = 0;
      // At low load port overlap makes the rotary idle unevenly.
      if (this.rotary) this.rotor = (this.rotor + (this.rpm * dt) / 240) % 1;
      const lope = this.rotary ? (1 - load) * Math.max(0, 1.7 - 5.4 * rev) * Math.sin(tau * this.rotor) : 0;
      // Idle hunts a little around the commanded RPM. The flywheel smooths
      // uneven cylinder output as speed builds.
      this.tail += (breath - this.tail) * this.surge;
      this.hunt += (this.tail - this.hunt) * this.idle;
      const advance = (this.rpm + lope * 135 + this.hunt * (1900 * (1 - rev) ** 2 + 570 * rev)) * this.toPhase;
      this.phase += advance;
      if (this.phase >= 1 + this.crankJitter) {
        this.phase -= 1;
        this.crankJitter = this.random() * (0.026 + 0.027 * (1 - rev) + 0.008 * load);
        // Short intermittent fuel cuts at the limiter. Avoid a tonal brick wall.
        const firing = this.rpm < 7030 || this.random() > 0.08;
        const cylinder = this.order[this.cylinder] * (1 + lope * 0.58);
        spark = firing ? cylinder * (1 + this.random() * (0.11 + 0.105 * (1 - rev) + 0.185 * load * rev)) : 0.035;
        // Differential pressure at the two collectors excites lower
        // orders without detuning the fundamental of the engine.
        bank = this.banks ? this.banks[this.cylinder] * spark : this.cylinder % 2 ? spark : -spark;
        this.cylinder = (this.cylinder + 1) % this.order.length;
        this.air = spark;
        // Each cylinder contributes a different little packet of pressure
        // during the cut. A short run of partial burns links the initial
        // report to clutch take-up; this isn't a second train of bangs.
        if (this.cut > 0 && this.cutStrength > 0.16) {
          const t = 1 - this.cut / this.cutLength;
          this.stumble = this.cutStrength * (0.28 + 0.27 * this.random()) * spark * (1 - 0.57 * t);
        }
        // Residual mixture lights in small, uneven groups of cylinders
        // behind the louder afterfire. A quiet burble never emits a flame.
        if (this.residual > 0.025 && this.random() > 0.88 - 0.39 * this.bleed) {
          this.bleed = this.residual;
          burble = this.residual * spark * (0.52 + 0.41 * this.random());
          this.miss = burble;
        }
        this.flutterAir = 0.75 * this.flutterAir + 0.25 * this.random();
      }
      this.miss *= this.barkDecay;
      this.air *= this.airDecay;
      const burst = this.afterburn(dt, rev);
      this.bark *= this.barkDecay;
      this.pop *= this.popDecay;
      this.puff *= this.bodyDecay;
      this.blast += (this.pop - this.blast) * this.downstroke;
      this.gate = (this.gate + (72 * this.pipePitch + 127 * this.pop) * dt) % 1;
      // High lift changes the induction spectrum under load. Use separate
      // entry/exit points so hovering around the crossover cannot chatter.
      let highPort = 0;
      if (this.highCam) {
        if (this.rpm > 5450 && load > 0.56) this.lifted = true;
        else if (this.rpm < 5050 || load < 0.33) this.lifted = false;
        this.camBlend += (+this.lifted - this.camBlend) * this.camTime;
        highPort = this.shortPort.tick(spark) * this.camBlend * load;
      }
      const cam = this.camBlend;
      let header = 0;
      if (this.longHeader) {
        const late = this.longHeader[this.headerIndex];
        this.longHeader[this.headerIndex] = Math.max(0, -bank);
        if (++this.headerIndex === this.longHeader.length) this.headerIndex = 0;
        header = this.headerBody.tick(Math.max(0, bank) + 0.82 * late) * load;
      }
      // Crank-synchronous exhaust and inlet pulses. A short noisy gas jet
      // follows each exhaust event and widens into a roar at full throttle.
      const gas = this.air * (0.061 + 0.17 * load);
      const fuel = 0.32 + 0.85 * load - 0.09 * rev;
      const pressure = fuel * spark + burst * 0.56 + this.stumble * spark * 1.8;
      const low = 0.55 * this.bass.tick(pressure) + 0.41 * this.body.tick(pressure);
      const throat = this.pipe.tick(pressure) * (0.19 + 0.22 * load);
      const bite = this.valve.tick(pressure) * (0.07 + 0.19 * load);
      const induction = this.inlet.tick(spark) * (0.052 + 0.33 * load * rev);
      const jet = this.bark * noise * this.noiseScale;
      this.jetHP += (jet - this.jetHP) * this.bangFilter;
      const concussion = this.report(burst);
      const tearing =
        this.lip.tick(burst) * 0.18 + this.scatter.tick(jet - this.jetHP) * 0.082 + this.crackle.tick(jet) * 0.067;
      const snap = concussion + tearing * this.reportTilt + this.pop * noise * 0.075;
      const after =
        0.37 * this.case.tick(burst) +
        0.45 * this.kick.tick(burst + burble * 0.36) +
        0.46 * this.rattle.tick(burble + this.stumble * spark) +
        0.09 * this.crack.tick(burst) +
        0.74 * this.chamber.tick(burst) +
        0.31 * this.collector.tick(burst) +
        this.pop * (0.8 * breath + 0.11 * noise) +
        this.blast * 0.39 * Math.sin(tau * this.gate) +
        this.puff * 0.41 * (low + throat + 0.24 * bite);
      // Valve pulses gate the turbulent air entering the airbox. Pass
      // it through two shorter resonances so a sustained high note
      // still has a grain that moves with the throttle and crank.
      const gust = (this.air + 0.36 * rev) * noise * load * (0.38 + 0.62 * rev);
      const rasp = (0.069 * this.airbox.tick(gust) + 0.057 * this.duct.tick(gust)) * this.noiseScale;
      const rumble = (this.tail - this.hunt) * (0.31 + load * (1.4 + rev * 0.95));
      this.aperture += (load - this.aperture) * this.open;
      const attack = Math.max(0, load - this.aperture) + 0.64 * this.clutch * load;
      const divided = (this.bank.tick(bank) * 0.39 + this.primary.tick(bank) * 0.46) * this.bankGain;
      const pulsation = low + throat + bite * this.rasp;
      const tuned = this.bell.tick(spark) * 0.38 + this.snarl.tick(spark) * 0.56;
      const bark = tuned * (0.075 + rev * 0.12 + 0.4 * attack + cam * 0.38) * load * this.rasp;
      const uneven = divided * (0.18 + 0.73 * load) * (1.11 - rev * 0.37);
      let combustion = this.exhaust
        ? this.exhaust.read(advance, rev, this.aperture) *
            (0.46 + 0.2 * rev + 1.52 * load + 0.81 * attack + this.miss) *
            this.exhaustGain +
          0.115 * pulsation
        : pulsation;
      let port = 0;
      if (this.exhaust?.intake) {
        const idle = Math.max(0, Math.min(1, 2.1 - 8 * rev)) * (1 - this.aperture);
        combustion += (0.63 * this.exhaust.idle - combustion) * idle;
        this.portBass += (this.exhaust.port - this.portBass) * this.portCorner;
        port =
          (this.exhaust.port - 0.67 * this.portBass) *
          this.inletGain *
          (0.085 + 1.08 * load + 0.54 * attack + 0.49 * rev * this.aperture + 0.32 * cam * load);
      }
      combustion = combustion * (1 + lope * 0.65) + uneven;
      if (this.rotary) combustion += (bite * 0.46 + induction * 0.65 + 0.22 * throat) * (0.35 + load);
      // The airbox arrives later and from farther forward than the tailpipe.
      // Feed only a little of it back into the exhaust so the two retain
      // separate attacks as the throttle snaps open and closed.
      const delayed = this.airDelay[this.airIndex];
      this.airDelay[this.airIndex] = port;
      if (++this.airIndex === this.airDelay.length) this.airIndex = 0;
      this.portLP += (port - this.portLP) * this.diffusion;
      // The throttle plate opens before the intake pressure settles.
      // The short gasp follows that difference and dies at steady load.
      const tip = Math.max(0, load - this.aperture - 0.06);
      const gasp = tip * (0.9 * tuned + 1.8 * rasp + 1.7 * (port - this.portLP));
      const inductionEdge = 0.46 * highPort + gasp;
      // The baffle attenuates high orders at cruise. Under load each
      // recorded pressure peak drives a short, non-repeating rush of gas.
      this.exhaustBass += (combustion - this.exhaustBass) * this.canCorner;
      this.flow += (load * (0.32 + 0.68 * rev) - this.flow) * this.fillTime;
      const opening = this.flow + attack * 0.58;
      const texture = (0.29 + Math.abs(combustion) + this.air * 0.56) * noise * this.noiseScale;
      const roar =
        this.caseAir.tick(texture) * 0.035 +
        this.box.tick(texture) * 0.047 +
        this.edge.tick(texture) * 0.049 * this.rasp;
      const outlet =
        this.exhaustBass + (combustion - this.exhaustBass) * (0.56 + 0.61 * opening + 0.35 * valveLift);
      // Recorded deceleration drives the uneven tail underneath discrete
      // pops. Release the stored mixture immediately if power resumes.
      const scavenging = this.miss + this.stumble + 0.42 * this.bleed;
      const portPressure = outlet * (1 + 0.15 * this.flutterAir + 0.44 * scavenging + 0.33 * this.chargeUp);
      const depth = this.burble.tick(burble) * 0.83 + gas * breath + after + rumble * 0.63 - 0.34 * header;
      const dry =
        this.silencer.tick(portPressure + depth + roar * (opening * 0.78 + scavenging), valveLift, effort) +
        rasp * 0.35 +
        bark +
        port * 0.17 +
        inductionEdge;
      const echo = this.pipeDelay[this.pipeIndex];
      const runner = this.manifoldDelay[this.runnerIndex];
      this.pipeDelay[this.pipeIndex] = dry - 0.19 * echo;
      this.manifoldDelay[this.runnerIndex] = induction + 0.23 * runner;
      if (++this.pipeIndex === this.pipeDelay.length) this.pipeIndex = 0;
      if (++this.runnerIndex === this.manifoldDelay.length) this.runnerIndex = 0;
      const wave = dry - 0.23 * echo;
      this.dc += (wave - this.dc) * this.highpass;
      // Retain low-order exhaust pressure at high rpm. Saturating the
      // entire outlet together turns the pull into a flat midrange buzz.
      this.bellows += (wave - this.bellows) * this.portCorner;
      const barrel = (this.bellows - this.dc) * load * (0.27 + 0.62 * rev);
      const pipe = 0.46 * clip((wave - this.dc) * (1.12 + load * 0.47)) + 0.32 * clip(barrel);
      const intake = (induction - 0.49 * runner + 0.2 * gas * noise) * (0.17 + attack * 0.24);
      // A lighter vibrating head cover and cam train are audible near
      // idle and from the bonnet. A rotary has no cam or lifter noise.
      const tick = this.rotary ? 0 : spark * (1 - 0.56 * rev);
      const mechanical =
        (this.lash.tick(tick) * 0.043 + this.casting.tick(tick) * 0.032) *
        (0.43 + 0.63 * this.front + 0.43 * (1 - load));
      const body =
        pipe * (0.77 + 0.15 * mode - 0.218 * this.front) * (0.87 + 0.13 * load) +
        intake * (1 + this.front * 0.36) +
        mechanical;
      this.smoothed += (body - this.smoothed) * (0.19 + 0.25 * load + 0.12 * rev);

      // Turbo pressure winds up slowly and vents quickly through the bypass.
      // The recirculation pulses spread apart as compressor speed drops.
      const target = this.turbo * load * Math.min(1, rev * 1.4);
      this.boost += (target - this.boost) * (target > this.boost ? this.grow : this.vent);
      this.spin += (this.boost - this.spin) * this.wheelTime;
      const flutter = this.flutter;
      this.flutter = Math.max(0, flutter - dt / (0.41 + 0.24 * this.flutterDepth));
      if (flutter) this.flutterPhase += (5 + flutter * flutter * (6 + this.flutterDepth * 11)) * dt;
      const pulse = flutter ? 0.5 + 0.5 * Math.cos(tau * this.flutterPhase) : 0;
      const surge = 1 - this.flutterDepth * (1 - pulse * pulse * pulse);
      // A compressor can flutter while coasting but the bypass closes
      // as soon as the throttle plate opens on the next gear.
      const openValve = (1 - 0.87 * load) * Math.min(1, (1 - flutter) * 56);
      const hiss = flutter * openValve * this.relief * surge;
      this.swing += (hiss - this.swing) * this.lowpass;
      const air = breath - this.noisePrev;
      this.noisePrev += air * this.airHP;
      const pressureNoise = air * (0.079 * this.boost + 0.46 * this.swing);
      // Compressor oscillation rides on a wider, pitched rush of air.
      // The turbine has its own inertia and coasts through quick shifts.
      const valveHz = (420 + 610 * this.spin + 405 * this.swing) * this.pipePitch;
      this.bypass = (this.bypass + valveHz * dt) % 1;
      const valve = Math.sin(this.bypass * tau) * this.swing * (0.014 + 0.04 * this.flutterDepth);
      this.whistle = (this.whistle + (490 + 1490 * this.spin + 225 * this.tail) * dt) % 1;
      const discharge = this.ventWhine.tick(air) * (0.039 * this.swing + 0.005 * this.boost) * this.noiseScale;
      // The rising whistle belongs to spool-up. Once the wheel catches
      // up, keep the broadband air and let the pitched component vanish.
      const spool = Math.max(0, this.boost - this.spin);
      const whistle = Math.sin(this.whistle * tau) * spool * (0.033 + 0.038 * this.flutterDepth);
      const turbo = pressureNoise + discharge + valve + whistle;
      const growl = (0.34 + 0.13 * this.front) * clip((0.48 * this.portLP + 0.52 * port) * 2.8);
      const spread = 0.154 * clip(delayed * 2.58) + 0.23 * clip(this.silencer.side * 1.82);
      this.bangLP += (snap - this.bangLP) * this.bangFilter;
      const bang = 0.53 * clip(this.bangLP * 1.62) * (1 - this.front * 0.38);
      // Output shaft mesh follows road speed through a free rev and
      // torque cut. Reverse brings the idler forward in the mix. The
      // forward gears only sing under load or on closed-throttle coast.
      this.meshHz += (hz - this.meshHz) * this.follow;
      this.mesh += this.meshHz * dt;
      if (this.mesh >= 1) this.mesh--;
      const coast = unit((rev - 0.19) * 1.45) * (1 - load);
      const level = reverse ? 0.033 + load * 0.019 : 0.006 * load + 0.011 * coast;
      const engaged = this.cut ? 0 : coupled;
      this.meshLevel += (level * engaged - this.meshLevel) * this.follow;
      const teethNoise = Math.sin(tau * this.mesh) * (1 + 0.42 * breath);
      const transmission = teethNoise * this.meshLevel * (0.83 + this.front * 0.4);
      const middle = this.smoothed + growl + bang + 0.13 * clip(gasp * 1.9) + transmission;
      left[i] = limit(middle + turbo * 1.14 - 0.056 * runner + spread);
      right[i] = limit(middle + turbo * 0.72 + 0.051 * runner - 0.81 * spread);
    }
    if (this.grit || this.ring > 0) this.debris(left, right);
  }
}

if (typeof registerProcessor === 'function') {
  class MotorProcessor extends AudioWorkletProcessor {
    constructor(options) {
      super();
      const { model, electric, pcm, induction } = options.processorOptions;
      this.engine = new Powertrain(sampleRate, model, electric, pcm, induction);
      this.port.onmessage = (event) => this.engine.control(event.data);
    }
    process(inputs, outputs) {
      this.engine.render(outputs[0][0], outputs[0][1]);
      if (this.engine.afterfire > 0) {
        this.port.postMessage(this.engine.afterfire);
        this.engine.afterfire = 0;
      }
      return true;
    }
  }
  registerProcessor('wollongong-powertrain', MotorProcessor);
}
