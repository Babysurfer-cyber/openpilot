import type { RemoteSignal } from '@carrot/protocol';
import type { Labels } from './labels';

type Words = Labels['key'];

// Linux input codes that a bare number would not explain. The rest keep their number.
const words: Record<string, keyof Words> = {
  177: 'wheelUp', 178: 'wheelDown',
  272: 'mouseLeft', 273: 'mouseRight', 274: 'mouseMiddle', 275: 'mouseSide', 276: 'mouseExtra',
  544: 'dpadUp', 545: 'dpadDown', 546: 'dpadLeft', 547: 'dpadRight',
};
const pads: Record<string, string> = {
  304: 'A', 305: 'B', 307: 'X', 308: 'Y', 310: 'L1', 311: 'R1', 312: 'L2', 313: 'R2',
  314: 'Select', 315: 'Start', 316: 'Home', 317: 'L3', 318: 'R3',
};

/** A learned button without its press kind, for example `key:177`, `swipe:x+` or `tap:25:500`. */
export function buttonName(base: string, t: Words) {
  const [kind, ...rest] = base.split(':');
  const value = rest.join(':');
  if (kind === 'swipe') return `${t.swipe} ${value.toUpperCase()}`;
  if (kind === 'tap') return `${t.tap} (${rest.join(', ')})`;
  if (kind !== 'key') return base;
  if (pads[value]) return `${t.gamepad} ${pads[value]}`;
  return words[value] ? t[words[value]] : `${t.key} ${value}`;
}

/** Relative axes 0 and 1 move a pointer, absolute axes 0 to 5 are sticks. */
export function signalName({ kind, code }: RemoteSignal, t: Labels) {
  const word = kind === 2 && code < 2 ? t.pointer : kind === 3 && code < 6 ? t.stick : '';
  return `${word} ${kind}/${code}`.trim();
}
