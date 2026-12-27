import {
  apiJson, dashcamDownloadUrl, dashcamRangeUrl, HttpError, type DashcamDownloadPreview, type DashcamFile, type DashcamRangePreview,
} from '@carrot/protocol';

import type { SegmentSelection } from '../snapshot';

type Kind = DashcamFile['kind'];
/** Every file of a segment, in the order of the lists. */
export const selectable: readonly Kind[] = ['front', 'wide', 'video', 'rlog', 'qlog', 'driver'];
export const defaults: readonly Kind[] = ['video', 'rlog'];
/** A time range offers the originals, all of them at first. */
export const ranged: readonly Kind[] = ['front', 'wide', 'video', 'rlog'];

function query({ revision, all, ids }: SegmentSelection) {
  return { revision, all, ...(ids.length ? { ids: ids.join(',') } : {}) };
}

const count = (value: unknown) => typeof value === 'number' && Number.isSafeInteger(value) && value >= 0;

export async function previewDownload(selection: SegmentSelection, signal: AbortSignal): Promise<DashcamDownloadPreview> {
  const data = await apiJson('get', '/api/v1/logs/routes/{route}/download/preview', {
    path: { route: selection.route }, query: query(selection), signal,
  });
  if (data?.selected !== selection.count || typeof data.stamp !== 'string' || !data.stamp
    || !Array.isArray(data.options) || data.options.length !== selectable.length) throw new HttpError('invalid');
  for (const kind of selectable) {
    const option = data.options.find(item => item?.kind === kind);
    if (!option || !count(option.files) || !count(option.bytes)
      || !Array.isArray(option.missing) || option.files + option.missing.length !== selection.count
      || option.missing.some(index => !count(index))) throw new HttpError('invalid');
  }
  return data;
}

export function downloadUrl(selection: SegmentSelection, stamp: string, kinds: readonly Kind[]) {
  return dashcamDownloadUrl(selection.route, { ...query(selection), stamp, kinds: kinds.join(',') });
}

export type Range = { start: number; end: number; kinds: readonly Kind[] };
const rangeQuery = ({ start, end, kinds }: Range) => ({ start, end, kinds: kinds.join(',') });

export async function previewRange(range: Range, signal: AbortSignal): Promise<DashcamRangePreview> {
  // The device reads the time of every stored segment first.
  const data = await apiJson('get', '/api/v1/logs/range/preview', { query: rangeQuery(range), signal, timeoutMs: 30_000 });
  const spans = (list: DashcamRangePreview['gaps']) => Array.isArray(list)
    && list.every(item => count(item?.start) && count(item.end) && item.start < item.end);
  if (!data || ![data.segments, data.files, data.bytes, data.untimed].every(count) || !spans(data.included) || !spans(data.gaps)
    || !Array.isArray(data.missing) || !data.missing.every(item => range.kinds.includes(item?.kind) && count(item.segments)))
    throw new HttpError('invalid');
  return data;
}

export const rangeUrl = (range: Range) => dashcamRangeUrl(rangeQuery(range));
