/**
 * The v4 4-DOF SCARA, hand-built (all heights and lengths from the config).
 * Replaced by the generic builder from the robot description in Phase 1.5 Step 3.
 */
import * as THREE from 'three';
import type { ScaraConfig } from '../api/messages';
import type { Euler3 } from '../viewer/parts';
import { NO_ROT, PartBuilder } from '../viewer/parts';
import type { RobotRig } from './types';

const DEG = Math.PI / 180;

export function buildLegacyScara(G: ScaraConfig): RobotRig {
  const bodyMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.3, metalness: 0.45 });
  const coverMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.35, metalness: 0.2 });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.45, metalness: 0.7 });
  const chromeMat = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.08, metalness: 0.95 });
  const goldMat = new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.3, metalness: 0.6 });
  const rubberMat = new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.9, metalness: 0.0 });
  const VERT: Euler3 = [Math.PI / 2, 0, 0]; // hull outline along +Z, extruded vertically

  const P = new PartBuilder();
  const base = P.root;
  const l1Bot = G.link1_y - G.link1_t / 2;
  const l1Top = G.link1_y + G.link1_t / 2;
  const l2Bot = G.link2_y - G.link2_t / 2;
  const l2Top = G.link2_y + G.link2_t / 2;

  // --- Static base column + rear cable duct
  P.cyl(base, 'base', 'base flange', darkMat, 0.17, 0.17, 0.02, [0, 0.01, 0]);
  P.cyl(base, 'base', 'column', bodyMat, 0.1, 0.115, G.column_top - 0.02, [0, 0.02 + (G.column_top - 0.02) / 2, 0]);
  P.box(base, 'base', 'cable duct', darkMat, 0.1, 0.24, 0.05, [0, 0.14, -0.135]);
  P.box(base, 'base', 'connector panel', coverMat, 0.07, 0.06, 0.006, [0, 0.07, -0.163]);

  // --- J1: link 1 (lower arm)
  const j1 = P.jointGroup(base);
  P.hull(j1, 'j1', 'link 1', bodyMat, 0.09, 0.07, G.L1, G.link1_t, [0, G.link1_y, 0], VERT);
  P.cyl(j1, 'j1', 'shoulder cap', coverMat, 0.06, 0.06, 0.008, [0, l1Top + 0.004, 0]);
  P.cyl(j1, 'j1', 'J2 motor', darkMat, 0.045, 0.045, 0.06, [0, l1Bot - 0.03, G.L1]);

  // --- J2: link 2 (upper arm), stacked above link 1 with a bearing gap
  const j2 = P.jointGroup(j1, [0, 0, G.L1]);
  P.cyl(j2, 'j2', 'elbow bearing', darkMat, 0.06, 0.06, l2Bot - (l1Top + 0.002), [0, (l2Bot + l1Top + 0.002) / 2, 0]);
  const quillHole = [{ x: 0, y: G.L2, r: 0.02 }];
  P.hull(j2, 'j2', 'link 2', bodyMat, 0.07, 0.055, G.L2, G.link2_t, [0, G.link2_y, 0], VERT, { holes: quillHole });
  P.hull(j2, 'j2', 'link 2 cover', coverMat, 0.06, 0.045, G.L2 - 0.07, 0.006, [0, l2Top + 0.003, 0], VERT);
  P.cyl(j2, 'j2', 'spline nut housing', darkMat, 0.042, 0.042, G.nut_top - G.nut_bottom, [0, (G.nut_top + G.nut_bottom) / 2, G.L2], NO_ROT, { rInner: 0.018 });
  P.box(j2, 'j2', 'J3/J4 motor pack', darkMat, 0.06, 0.05, 0.08, [0, l2Top + 0.025, G.L2 - 0.12]);

  // --- J3: vertical spline shaft (moves with the stroke)
  const j3 = P.jointGroup(j2, [0, G.flange_y0, G.L2]);
  P.cyl(j3, 'j3', 'spline shaft', chromeMat, 0.016, 0.016, G.shaft_len, [0, G.shaft_len / 2, 0]);
  P.cyl(j3, 'j3', 'shaft stopper', darkMat, 0.022, 0.022, 0.015, [0, G.shaft_len - 0.0075, 0]);

  // --- J4: tool roll - flange, tool body, suction cup ending on the TCP
  const j4 = P.jointGroup(j3);
  const T = G.tool_len;
  P.cyl(j4, 'j4', 'tool flange', chromeMat, 0.03, 0.03, 0.01, [0, -0.005, 0]);
  P.cyl(j4, 'j4', 'tool body', darkMat, 0.022, 0.022, 0.05, [0, -0.035, 0]);
  P.box(j4, 'j4', 'tool roll index', goldMat, 0.012, 0.03, 0.006, [0.026, -0.035, 0]);
  P.cyl(j4, 'j4', 'vacuum stem', chromeMat, 0.008, 0.008, T - 0.07, [0, -(0.06 + (T - 0.07) / 2), 0]);
  P.cyl(j4, 'j4', 'suction cup', rubberMat, 0.012, 0.03, 0.03, [0, -(T - 0.015), 0]);
  const tcp = P.tcpAnchor(j4, -T);

  const [g1, g2, g3, g4] = P.joints as [THREE.Group, THREE.Group, THREE.Group, THREE.Group];
  return {
    root: P.root,
    tcp,
    applyJoints(qUi) {
      g1.rotation.y = qUi[0]! * DEG;
      g2.rotation.y = qUi[1]! * DEG;
      g3.position.y = G.flange_y0 - qUi[2]! / 1000.0;
      g4.rotation.y = qUi[3]! * DEG;
    },
  };
}
