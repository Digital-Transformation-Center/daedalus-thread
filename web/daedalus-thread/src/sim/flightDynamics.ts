/**
 * 6-DOF rigid-body aerodynamic flight dynamics engine for the HeeWing T1-S Ranger.
 *
 * Body frame (Three.js right-handed Y-up):
 *   +X = Right wing
 *   +Y = Up (dorsal)
 *   -Z = Forward (nose)
 */

import * as THREE from 'three';
import {
  AIR_DENSITY_KG_M3,
  GRAVITY_MPS2,
  T1S_PLATFORM,
  type AeroModel,
} from './t1sSpecs';

export interface FlightControls {
  aileron: number;  // [-1, +1] positive = roll right
  elevator: number; // [-1, +1] positive = pull up (nose up)
  throttle: number; // [0, 1]
  rudder: number;   // [-1, +1] positive = yaw right (differential thrust)
}

export interface ForceVectors {
  liftWorld: THREE.Vector3;
  dragWorld: THREE.Vector3;
  thrustWorld: THREE.Vector3;
  weightWorld: THREE.Vector3;
}

export interface FlightState {
  position: THREE.Vector3;
  velocity: THREE.Vector3;
  orientation: THREE.Quaternion;
  omegaBody: THREE.Vector3;
  airspeedMps: number;
  groundSpeedMps: number;
  alphaDeg: number;
  betaDeg: number;
  cl: number;
  cd: number;
  liftToDrag: number;
  thrustLeftN: number;
  thrustRightN: number;
  powerWatts: number;
  currentAmps: number;
  energyRemainingWh: number;
  isStalling: boolean;
  isOnGround: boolean;
  flightTimeSec: number;
  pitchDeg: number;
  rollDeg: number;
  headingDeg: number;
  forces: ForceVectors;
}

function clamp(val: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, val));
}

function sigmoid(x: number): number {
  return 1 / (1 + Math.exp(-clamp(x, -20, 20)));
}

/**
 * Fixed-timestep 6-DOF aerodynamic simulator.
 */
export class FlightDynamics {
  private aero: AeroModel;
  private state: FlightState;
  private windSpeedMps = 2.0;
  private windDirRad = Math.PI * 0.25;
  private autoYawAssist = true;
  private readonly subStepDt = 1 / 120;
  private accumulator = 0;

  constructor(aero: AeroModel) {
    this.aero = aero;
    this.state = this.createInitialState();
    this.resetCruise();
  }

  private createInitialState(): FlightState {
    return {
      position: new THREE.Vector3(0, 35, 0),
      velocity: new THREE.Vector3(0, 0, -16),
      orientation: new THREE.Quaternion(),
      omegaBody: new THREE.Vector3(0, 0, 0),
      airspeedMps: 16,
      groundSpeedMps: 16,
      alphaDeg: 2,
      betaDeg: 0,
      cl: 0.32,
      cd: 0.035,
      liftToDrag: 9.1,
      thrustLeftN: 0.4,
      thrustRightN: 0.4,
      powerWatts: 28,
      currentAmps: 1.9,
      energyRemainingWh: T1S_PLATFORM.batteryEnergyWh,
      isStalling: false,
      isOnGround: false,
      flightTimeSec: 0,
      pitchDeg: 2,
      rollDeg: 0,
      headingDeg: 0,
      forces: {
        liftWorld: new THREE.Vector3(),
        dragWorld: new THREE.Vector3(),
        thrustWorld: new THREE.Vector3(),
        weightWorld: new THREE.Vector3(),
      },
    };
  }

  /** Updates the aerodynamic model without resetting aircraft position. */
  public setAeroModel(aero: AeroModel): void {
    this.aero = aero;
  }

  public setWind(speedMps: number, directionDeg = 45): void {
    this.windSpeedMps = clamp(speedMps, 0, 12);
    this.windDirRad = (directionDeg * Math.PI) / 180;
  }

  public setAutoYawAssist(enabled: boolean): void {
    this.autoYawAssist = enabled;
  }

  /** Resets the aircraft into steady level cruise at 35 m altitude. */
  public resetCruise(): void {
    const speed = this.aero.cruiseSpeedMps;
    this.state.position.set(0, 35, 110);
    this.state.orientation.setFromEuler(new THREE.Euler(0.035, 0, 0, 'YXZ'));
    this.state.velocity.set(0, 0, -speed);
    this.state.omegaBody.set(0, 0, 0);
    this.state.energyRemainingWh = T1S_PLATFORM.batteryEnergyWh;
    this.state.flightTimeSec = 0;
    this.state.isOnGround = false;
    this.state.isStalling = false;
    this.accumulator = 0;
    this.updateDerivedTelemetry();
  }

  /** Resets the aircraft to a realistic hand-launch toss above the runway threshold. */
  public resetHandLaunch(): void {
    this.state.position.set(0, 2.0, 50);
    this.state.orientation.setFromEuler(new THREE.Euler(0.14, 0, 0, 'YXZ'));
    this.state.velocity.set(0, 1.4, -11.5);
    this.state.omegaBody.set(0, 0, 0);
    this.state.energyRemainingWh = T1S_PLATFORM.batteryEnergyWh;
    this.state.flightTimeSec = 0;
    this.state.isOnGround = false;
    this.state.isStalling = false;
    this.accumulator = 0;
    this.updateDerivedTelemetry();
  }

  public getState(): FlightState {
    return this.state;
  }

  /**
   * Advances the physics simulation by frameDt seconds using 120 Hz sub-steps.
   */
  public step(frameDt: number, controls: FlightControls): FlightState {
    const clampedDt = clamp(frameDt, 0, 0.05);
    this.accumulator += clampedDt;
    while (this.accumulator >= this.subStepDt) {
      this.integrateSubStep(this.subStepDt, controls);
      this.accumulator -= this.subStepDt;
    }
    this.updateDerivedTelemetry();
    return this.state;
  }

  private sampleWindWorld(t: number): THREE.Vector3 {
    if (this.windSpeedMps <= 0.01) {
      return new THREE.Vector3(0, 0, 0);
    }
    const gust = 1 + 0.18 * Math.sin(t * 0.7) + 0.1 * Math.cos(t * 1.9);
    const mag = this.windSpeedMps * gust;
    const vx = Math.sin(this.windDirRad) * mag;
    const vz = Math.cos(this.windDirRad) * mag;
    const vy = 0.08 * mag * Math.sin(t * 1.3);
    return new THREE.Vector3(vx, vy, vz);
  }

  private integrateSubStep(dt: number, controls: FlightControls): void {
    const a = this.aero;
    const s = this.state;
    s.flightTimeSec += dt;

    const qInv = s.orientation.clone().invert();
    const windWorld = this.sampleWindWorld(s.flightTimeSec);
    const vAirWorld = s.velocity.clone().sub(windWorld);
    const vBody = vAirWorld.clone().applyQuaternion(qInv);

    const u = -vBody.z; // forward speed
    const v = vBody.x;  // right sideslip
    const wDown = -vBody.y; // downward velocity
    const airspeed = Math.max(0.5, vBody.length());
    s.airspeedMps = vBody.length();
    s.groundSpeedMps = s.velocity.length();

    const alpha = Math.atan2(wDown, Math.max(0.5, Math.abs(u)));
    const beta = Math.asin(clamp(v / airspeed, -1, 1));
    s.alphaDeg = (alpha * 180) / Math.PI;
    s.betaDeg = (beta * 180) / Math.PI;

    // Nonlinear NACA 2412 lift & post-stall blend.
    const alphaStall = (13.5 * Math.PI) / 180;
    const blend = sigmoid((Math.abs(alpha) - alphaStall) / 0.045);
    const clLinear = a.cl0 + a.clAlpha * alpha;
    const clPostStall = 1.05 * Math.sin(2 * alpha);
    const cl = (1 - blend) * clLinear + blend * clPostStall;
    const ar = Math.max(2.0, a.config.aspectRatio);
    const cdInduced = (cl * cl) / (Math.PI * ar * a.oswaldE);
    const cdPostStall = 1.25 * Math.sin(alpha) * Math.sin(alpha);
    const cd = a.cd0 + (1 - blend) * cdInduced + blend * cdPostStall;

    s.cl = cl;
    s.cd = cd;
    s.liftToDrag = cd > 1e-4 ? cl / cd : 0;
    s.isStalling = Math.abs(alpha) > alphaStall && airspeed > 2.5;

    const qBar = 0.5 * AIR_DENSITY_KG_M3 * airspeed * airspeed;
    const liftMag = qBar * a.wingAreaM2 * cl;
    const dragMag = qBar * a.wingAreaM2 * cd;

    // Aerodynamic forces in body frame (+X right, +Y up, -Z forward).
    const airDir = vBody.clone().normalize();
    const liftBody = new THREE.Vector3(0, liftMag * Math.cos(alpha), -liftMag * Math.sin(alpha));
    const dragBody = airDir.clone().multiplyScalar(-dragMag);
    const sideForceBody = new THREE.Vector3(-qBar * a.wingAreaM2 * a.cyBeta * beta, 0, 0);

    // Twin leading-edge FX-1406-3150KV + 3830 propeller thrust with advance-ratio decay.
    const throttle = clamp(controls.throttle, 0, 1);
    const advanceDecay = clamp(1 - 0.72 * (Math.max(0, u) / T1S_PLATFORM.propPitchSpeedMps), 0.12, 1);
    const baseThrustPerMotor = throttle * T1S_PLATFORM.maxStaticThrustPerMotorN * advanceDecay;
    const diffMix = clamp(controls.rudder, -1, 1) * 0.35 * throttle;
    const thrustLeft = clamp(baseThrustPerMotor * (1 + diffMix), 0, T1S_PLATFORM.maxStaticThrustPerMotorN);
    const thrustRight = clamp(baseThrustPerMotor * (1 - diffMix), 0, T1S_PLATFORM.maxStaticThrustPerMotorN);
    s.thrustLeftN = thrustLeft;
    s.thrustRightN = thrustRight;
    const totalThrustN = thrustLeft + thrustRight;
    const thrustBody = new THREE.Vector3(0, 0, -totalThrustN);

    // Electrical draw estimate (W).
    const shaftPower = totalThrustN * Math.max(4, airspeed);
    s.powerWatts = 12 + shaftPower / 0.65;
    s.currentAmps = s.powerWatts / T1S_PLATFORM.batteryVoltageV;
    s.energyRemainingWh = Math.max(0, s.energyRemainingWh - (s.powerWatts * dt) / 3600);

    // Weight in body frame.
    const weightWorld = new THREE.Vector3(0, -a.totalMassKg * GRAVITY_MPS2, 0);
    const weightBody = weightWorld.clone().applyQuaternion(qInv);

    const totalForceBody = new THREE.Vector3()
      .add(liftBody)
      .add(dragBody)
      .add(sideForceBody)
      .add(thrustBody)
      .add(weightBody);

    // Store world-space force vectors for optional 3D HUD arrows.
    s.forces.liftWorld.copy(liftBody).applyQuaternion(s.orientation);
    s.forces.dragWorld.copy(dragBody).applyQuaternion(s.orientation);
    s.forces.thrustWorld.copy(thrustBody).applyQuaternion(s.orientation);
    s.forces.weightWorld.copy(weightWorld);

    // Aerodynamic moments in body frame:
    // +omega.x = pitch up, +omega.y = yaw left, +omega.z = roll left.
    const qRate = (s.omegaBody.x * a.macM) / (2 * airspeed);
    const pRate = (-s.omegaBody.z * a.spanM) / (2 * airspeed);
    const rRate = (-s.omegaBody.y * a.spanM) / (2 * airspeed);

    // Scale normalized stick commands [-1, +1] to physical control deflections (rad).
    const maxAileronRad = 0.23; // ~13 deg effective -> ~280 deg/s at 16 m/s on 800 mm wing
    const maxElevatorRad = 0.30; // ~17 deg effective -> smooth, responsive pitch authority
    const ail = clamp(controls.aileron, -1, 1);
    const elev = clamp(controls.elevator, -1, 1);
    const rud = clamp(controls.rudder, -1, 1);

    // Pitch moment: negative staticMargin causes unstable pitch-up divergence.
    const cm0 = -0.04;
    const stallNoseDrop = a.staticMargin > 0.02 ? -0.18 * blend : 0.12 * blend;
    const cm =
      cm0 +
      a.cmTrim -
      a.clAlpha * a.staticMargin * alpha +
      a.cmDe * (elev * maxElevatorRad) +
      a.cmq * qRate +
      stallNoseDrop;
    const mx = qBar * a.wingAreaM2 * a.macM * cm;

    // Roll moment (+roll right corresponds to -omega.z).
    const stallWingDrop = blend * 0.045 * Math.sin(s.flightTimeSec * 4.3);
    const clRoll = a.clDa * (ail * maxAileronRad) + a.clp * pRate + a.clBeta * beta + stallWingDrop;
    const mz = -(qBar * a.wingAreaM2 * a.spanM * clRoll);

    // Yaw moment (+yaw right corresponds to -omega.y).
    const adverseYaw = -0.03 * (ail * maxAileronRad) * cl;
    const turnCoord = this.autoYawAssist ? 0.14 * ail : 0;
    const cnYaw = a.cnBeta * beta + a.cnr * rRate + adverseYaw + 0.04 * (rud + turnCoord);
    const diffTorque = (thrustLeft - thrustRight) * T1S_PLATFORM.motorSpanYM;
    const my = -(qBar * a.wingAreaM2 * a.spanM * cnYaw + diffTorque);

    // Rotational acceleration with Euler cross-coupling mapped to body frame:
    // +X = pitch (iyy), +Y = yaw (izz), -Z = roll (ixx).
    const wx = s.omegaBody.x;
    const wy = s.omegaBody.y;
    const wz = s.omegaBody.z;
    const alphaX = (mx - (a.ixx - a.izz) * wy * wz) / a.iyy;
    const alphaY = (my - (a.iyy - a.ixx) * wz * wx) / a.izz;
    const alphaZ = (mz - (a.izz - a.iyy) * wx * wy) / a.ixx;

    s.omegaBody.x = clamp(wx + alphaX * dt, -14, 14);
    s.omegaBody.y = clamp(wy + alphaY * dt, -10, 10);
    s.omegaBody.z = clamp(wz + alphaZ * dt, -16, 16);

    // Linear integration in world frame.
    const accelWorld = totalForceBody.applyQuaternion(s.orientation).divideScalar(a.totalMassKg);
    s.velocity.addScaledVector(accelWorld, dt);
    s.position.addScaledVector(s.velocity, dt);

    // Quaternion integration.
    const dq = new THREE.Quaternion(
      0.5 * (s.omegaBody.x * dt),
      0.5 * (s.omegaBody.y * dt),
      0.5 * (s.omegaBody.z * dt),
      0
    );
    const qDot = s.orientation.clone().multiply(dq);
    s.orientation.x += qDot.x;
    s.orientation.y += qDot.y;
    s.orientation.z += qDot.z;
    s.orientation.w += qDot.w;
    s.orientation.normalize();

    // Ground belly-skid contact & damping at y = 0.06 m.
    if (s.position.y <= 0.06) {
      s.position.y = 0.06;
      if (s.velocity.y < 0) {
        s.velocity.y = 0;
      }
      s.velocity.x *= Math.exp(-2.8 * dt);
      s.velocity.z *= Math.exp(-2.8 * dt);
      s.omegaBody.multiplyScalar(Math.exp(-8.0 * dt));
      const euler = new THREE.Euler().setFromQuaternion(s.orientation, 'YXZ');
      euler.x *= Math.exp(-6.0 * dt);
      euler.z *= Math.exp(-6.0 * dt);
      s.orientation.setFromEuler(euler);
      s.isOnGround = true;
    } else {
      s.isOnGround = false;
    }
  }

  private updateDerivedTelemetry(): void {
    const euler = new THREE.Euler().setFromQuaternion(this.state.orientation, 'YXZ');
    this.state.pitchDeg = (euler.x * 180) / Math.PI;
    this.state.rollDeg = (-euler.z * 180) / Math.PI;
    let hdg = ((-euler.y * 180) / Math.PI) % 360;
    if (hdg < 0) hdg += 360;
    this.state.headingDeg = hdg;
  }
}
