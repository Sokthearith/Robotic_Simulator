/**
 * Import STEP (ADR-0032, docs/ROBOT_EDITOR.md): the user's CAD assembly draws
 * the robot. The Robot tab's *Import STEP…* button calls `importStep`:
 *
 * 1. read the file in the browser (`read.ts`: `occt-import-js`, lazy, in a worker);
 * 2. ask which link each part rides on, and the CAD frame (`dialog.ts`);
 * 3. make sure the robot is saved as the user's own (a built-in one is saved
 *    as a copy first: the table's Save asks for a name);
 * 4. post the triangles; the backend places them with its FK, writes GLBs,
 *    saves the robot file and returns it (`POST /api/editor/robots/{name}/cad`).
 */
import { attachCad } from '../../api/rest';
import type { EditorDraft } from '../../api/messages';
import { movingJoints } from '../table/draft';
import { askCadAssignment } from './dialog';
import { buildParts, cadFrame, listParts, type RobotLinks } from './model';
import { readStepFile, type ReadStage } from './read';

export const STEP_PICK_HINT = 'Draw the robot from your own CAD: a STEP assembly (.step, .stp) modelled in the zero pose';
export const STEP_ACCEPT = '.step,.stp,.STEP,.STP';

export interface StepImportHost {
  draft(): EditorDraft | null;
  /** Save the draft as a user robot if it isn't one already (asks a name): the name, or null. */
  ensureSaved(): Promise<string | null>;
  /** The robot was saved with its CAD parts. */
  opened(robot: EditorDraft, name: string, warnings: readonly string[], meshes: number): void;
  say(kind: 'ok' | 'error' | 'info', text: string): void;
}

const STAGE_TEXT: Record<ReadStage, string> = {
  loading: 'loading the STEP reader (about 7 MB, the first time only)…',
  reading: 'reading the parts…',
};

function robotLinks(draft: EditorDraft): RobotLinks {
  const links = (Array.isArray(draft['links']) ? draft['links'] : [])
    .map((l) => (typeof l === 'object' && l !== null ? String((l as Record<string, unknown>)['name'] ?? '') : ''))
    .filter(Boolean);
  const base = typeof draft['base_link'] === 'string' ? draft['base_link'] : (links[0] ?? '');
  return { links, base, joints: movingJoints(draft).map((j) => ({ name: j.name, child: j.child })) };
}

export async function importStep(file: File, host: StepImportHost): Promise<void> {
  const draft = host.draft();
  if (!draft) return;
  let read;
  try {
    host.say('info', `Reading ${file.name}: ${STAGE_TEXT.loading}`);
    read = await readStepFile(file, (stage) => host.say('info', `Reading ${file.name}: ${STAGE_TEXT[stage]}`));
  } catch (err) {
    host.say('error', message(err));
    return;
  }
  const rows = listParts(read);
  host.say('info', `${file.name}: ${rows.length} part${rows.length === 1 ? '' : 's'}. Pick a link for each.`);
  const choices = await askCadAssignment(file.name, rows, robotLinks(draft), read.unit);
  if (!choices) {
    host.say('info', 'STEP import cancelled: nothing changed.');
    return;
  }
  const parts = buildParts(read, rows, choices.links);
  if (!parts.length) {
    host.say('error', 'Nothing is assigned: pick a link for at least one part.');
    return;
  }
  const name = await host.ensureSaved();
  if (!name) {
    host.say('info', 'The CAD goes on a saved robot of yours: save the robot, then import the STEP file again.');
    return;
  }
  host.say('info', `Placing ${parts.length} CAD solid${parts.length === 1 ? '' : 's'} on ${name}…`);
  try {
    const result = await attachCad(name, {
      parts,
      frame: cadFrame(choices.unit, choices.up, choices.offsetMm),
      keep_shapes: choices.keepShapes,
    });
    host.opened(result.robot, result.name, result.warnings, result.meshes.length);
  } catch (err) {
    host.say('error', `The CAD parts weren't added: ${message(err)}`);
  }
}

function message(err: unknown): string {
  return err instanceof Error ? err.message : String(err);
}
