import type { ModelChoice, ModelSnapshot } from '@carrot/protocol';
import type { Labels } from './labels';

/** The device adds a model that is no longer offered only as the selected ID. */
export function choices(data: ModelSnapshot): ModelChoice[] {
  if (data.choices.some(choice => choice.id === data.selected)) return data.choices;
  return [...data.choices, { id: data.selected, name: data.pending_name, noo: false, downloaded: false }];
}

export function description(item: ModelChoice, data: ModelSnapshot, t: Labels) {
  const details = [item.noo ? t.noo : t.noNav];
  if (item.id === data.downloading) details.push(t.downloading);
  else details.push(item.downloaded ? t.downloaded : t.download);
  return details.join(' · ');
}
