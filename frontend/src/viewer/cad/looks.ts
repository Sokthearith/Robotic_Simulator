/**
 * Materials for procedural parts (P7-T9): the part's own paint (its robot-file
 * material, with `finish` setting metalness and roughness) and fixed detail
 * materials (dark trim, bright steel, rubber, an accent colour). One set per
 * built robot, so disposing a robot (the ghost does) never touches another's.
 */
import * as THREE from 'three';
import type { Slot } from './kit';

export type Finish = 'metallic' | 'matte' | 'gloss';

/** Metalness and roughness per finish (no environment map in the scene: metal stays moderate). */
export const FINISHES: Record<Finish, { metalness: number; roughness: number }> = {
  metallic: { metalness: 0.6, roughness: 0.32 },
  matte: { metalness: 0.08, roughness: 0.78 },
  gloss: { metalness: 0.15, roughness: 0.2 },
};

const DETAILS: Record<Exclude<Slot, 'main' | 'accent'>, { color: string; metalness: number; roughness: number }> = {
  trim: { color: '#2b3038', metalness: 0.35, roughness: 0.5 },
  steel: { color: '#d4d8de', metalness: 0.55, roughness: 0.3 },
  rubber: { color: '#1a1c20', metalness: 0, roughness: 0.9 },
};

const HEX = /^#[0-9a-f]{6}$/i;

export class PartLooks {
  private readonly cache = new Map<string, THREE.MeshStandardMaterial>();

  /** `base` gives the part's own material (the robot file's) when it has no finish. */
  constructor(private readonly base: (name: string | null) => THREE.MeshStandardMaterial) {}

  private get(key: string, make: () => THREE.MeshStandardMaterial): THREE.MeshStandardMaterial {
    let m = this.cache.get(key);
    if (!m) {
      m = make();
      this.cache.set(key, m);
    }
    return m;
  }

  /** The material of each slot, in order. */
  materials(slots: readonly Slot[], material: string | null, finish: Finish | null, accent: string): THREE.Material[] {
    return slots.map((slot) => {
      if (slot === 'main') {
        const own = this.base(material);
        if (!finish || !(finish in FINISHES)) return own;
        return this.get(`main|${material ?? ''}|${finish}`, () => {
          const m = own.clone();
          Object.assign(m, FINISHES[finish]);
          return m;
        });
      }
      if (slot === 'accent') {
        const color = HEX.test(accent) ? accent : '#f59e0b';
        return this.get(`accent|${color}`, () => new THREE.MeshStandardMaterial({ color, metalness: 0.2, roughness: 0.35 }));
      }
      return this.get(slot, () => new THREE.MeshStandardMaterial(DETAILS[slot]));
    });
  }
}
