/**
 * The v4 6-DOF articulated arm, hand-built (all lengths from the config).
 * Replaced by the generic builder from the robot description in Phase 1.5 Step 3.
 */
import * as THREE from 'three';
import type { ArticulatedConfig } from '../api/messages';
import { AXIS_Z, NO_ROT, PartBuilder } from '../viewer/parts';
import type { RobotRig } from './types';

const DEG = Math.PI / 180;

export function buildLegacyArticulated(G: ArticulatedConfig): RobotRig {
  const LB = G.L_base;
  const LU = G.L_boom;
  const LF = G.L_forearm;
  const LT = G.L_tool;

  const orange = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.35, metalness: 0.35 });
  const graphite = new THREE.MeshStandardMaterial({ color: 0x1f2937, roughness: 0.45, metalness: 0.6 });
  const steel = new THREE.MeshStandardMaterial({ color: 0x9ca3af, roughness: 0.25, metalness: 0.9 });
  const chrome = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.1, metalness: 0.95 });

  const P = new PartBuilder();
  const base = P.root;

  // --- Static base: floor flange, low pedestal, anchor bolts (0 .. 0.06 m).
  // Kept low so the upper-arm plates clear the turntable at Q2 = +110 deg.
  const pedTop = 0.06;
  const turnTop = 0.09;
  P.cyl(base, 'base', 'floor flange', graphite, 0.2, 0.2, 0.02, [0, 0.01, 0]);
  P.cyl(base, 'base', 'pedestal', graphite, 0.15, 0.17, pedTop - 0.02, [0, (pedTop + 0.02) / 2, 0]);
  for (let k = 0; k < 8; k++) {
    const t = ((k + 0.5) * Math.PI) / 4;
    P.cyl(base, 'base', 'anchor bolt', steel, 0.009, 0.009, 0.012, [0.185 * Math.cos(t), 0.026, 0.185 * Math.sin(t)], NO_ROT, { segments: 6 });
  }

  // --- J1 turntable + shoulder yoke (frame origin on the shoulder axis)
  const j1 = P.jointGroup(base, [0, LB, 0]);
  P.cyl(j1, 'j1', 'turntable', orange, 0.14, 0.14, turnTop - pedTop, [0, (turnTop + pedTop) / 2 - LB, 0]);
  const yokeZ = 0.085;
  const yokeT = 0.025;
  const yokeH = LB - turnTop;
  for (const s of [-1, 1]) {
    P.box(j1, 'j1', 'shoulder yoke upright', orange, 0.1, yokeH, yokeT, [0, -yokeH / 2, s * yokeZ]);
    P.cyl(j1, 'j1', 'shoulder yoke boss', orange, 0.05, 0.05, yokeT, [0, 0, s * yokeZ], AXIS_Z);
  }
  const motorZ0 = yokeZ + yokeT / 2;
  P.cyl(j1, 'j1', 'J2 motor', graphite, 0.045, 0.045, 0.07, [0, 0, motorZ0 + 0.035], AXIS_Z);
  P.cyl(j1, 'j1', 'J2 motor cap', steel, 0.03, 0.03, 0.01, [0, 0, motorZ0 + 0.075], AXIS_Z);
  P.cyl(j1, 'j1', 'J2 gearbox cover', graphite, 0.05, 0.05, 0.02, [0, 0, -(motorZ0 + 0.01)], AXIS_Z);

  // --- J2 upper arm: twin side plates so the forearm can fold between them
  const j2 = P.jointGroup(j1);
  const plateZ = 0.055;
  const plateT = 0.025; // plates occupy |z| 0.0425 .. 0.0675
  P.cyl(j2, 'j2', 'shoulder hub', graphite, 0.055, 0.055, 2 * (plateZ + plateT / 2), [0, 0, 0], AXIS_Z);
  P.cyl(j2, 'j2', 'shoulder pin', steel, 0.018, 0.018, 0.22, [0, 0, 0], AXIS_Z, { noCollide: true });
  for (const s of [-1, 1]) {
    P.hull(j2, 'j2', 'upper arm plate', orange, 0.06, 0.05, LU, plateT, [0, 0, s * plateZ]);
  }
  const tunnel = plateZ - plateT / 2; // 0.0425 clear half-width between plates
  P.box(j2, 'j2', 'upper arm brace', orange, 0.06, 0.12, 2 * tunnel, [0, 0.17, 0]);
  P.cyl(j2, 'j2', 'elbow pin', steel, 0.014, 0.014, 2 * (plateZ + plateT / 2) + 0.01, [0, LU, 0], AXIS_Z, { noCollide: true });
  const m3z = plateZ + plateT / 2;
  P.cyl(j2, 'j2', 'J3 motor', graphite, 0.04, 0.04, 0.06, [0, LU, m3z + 0.03], AXIS_Z);
  P.cyl(j2, 'j2', 'J3 motor cap', steel, 0.026, 0.026, 0.01, [0, LU, m3z + 0.065], AXIS_Z);

  // --- J3 elbow housing (non-rolling part of the forearm)
  const j3 = P.jointGroup(j2, [0, LU, 0]);
  const foreHalf = 0.0375; // stays inside the 0.0425 tunnel
  P.cyl(j3, 'j3', 'elbow hub', graphite, 0.05, 0.05, 2 * foreHalf, [0, 0, 0], AXIS_Z);
  P.hull(j3, 'j3', 'forearm housing', orange, 0.04, 0.042, 0.14, 2 * foreHalf - 0.005, [0, -0.08, 0]);
  P.cyl(j3, 'j3', 'J4 roll bearing', graphite, 0.038, 0.038, 0.04, [0, 0.08, 0]);

  // --- J4 forearm roll: tube + wrist fork
  const j4 = P.jointGroup(j3);
  P.cyl(j4, 'j4', 'roll collar', graphite, 0.038, 0.038, 0.02, [0, 0.115, 0]);
  const forkY0 = LF - 0.065;
  P.cyl(j4, 'j4', 'forearm tube', orange, 0.03, 0.034, forkY0 - 0.125, [0, (0.125 + forkY0) / 2, 0]);
  P.box(j4, 'j4', 'wrist fork block', orange, 0.064, 0.02, 0.088, [0, forkY0 + 0.01, 0]);
  for (const s of [-1, 1]) {
    P.hull(j4, 'j4', 'wrist fork plate', orange, 0.032, 0.032, LF - (forkY0 + 0.015), 0.014, [0, forkY0 + 0.015, s * 0.037]);
  }

  // --- J5 wrist pitch body (sits in the fork with 2 mm running gap)
  const j5 = P.jointGroup(j4, [0, LF, 0]);
  P.cyl(j5, 'j5', 'wrist hub', graphite, 0.028, 0.028, 0.056, [0, 0, 0], AXIS_Z);
  P.cyl(j5, 'j5', 'wrist pin', steel, 0.009, 0.009, 0.095, [0, 0, 0], AXIS_Z, { noCollide: true });
  P.cyl(j5, 'j5', 'wrist nose', graphite, 0.026, 0.028, 0.045, [0, 0.0225, 0]);

  // --- J6 tool roll: flange + parallel gripper, fingertips end exactly on the TCP
  const j6 = P.jointGroup(j5);
  P.cyl(j6, 'j6', 'tool flange', chrome, 0.03, 0.03, 0.008, [0, 0.049, 0]);
  P.box(j6, 'j6', 'gripper body', graphite, 0.07, 0.03, 0.035, [0, 0.068, 0]);
  const fingerLen = LT - 0.083;
  for (const s of [-1, 1]) {
    P.box(j6, 'j6', 'gripper finger', steel, 0.012, fingerLen, 0.022, [s * 0.017, 0.083 + fingerLen / 2, 0]);
  }
  const tcp = P.tcpAnchor(j6, LT);

  const [g1, g2, g3, g4, g5, g6] = P.joints as [THREE.Group, THREE.Group, THREE.Group, THREE.Group, THREE.Group, THREE.Group];
  return {
    root: P.root,
    tcp,
    applyJoints(qUi) {
      const q = qUi.map((deg) => deg * DEG);
      g1.rotation.y = q[0]!;
      g2.rotation.z = q[1]!;
      g3.rotation.z = q[2]!;
      g4.rotation.y = q[3]!;
      g5.rotation.z = q[4]!;
      g6.rotation.y = q[5]!;
    },
  };
}
