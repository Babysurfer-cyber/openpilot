import { createSignal, createUniqueId, For, Show } from 'solid-js';
import type { ModelSnapshot } from '@carrot/protocol';
import { Checkbox, ProgressBar } from '@carrot/ui';
import { SystemRow } from '../system-row';
import type { Labels } from './labels';
import { choices, description } from './presentation';
import type { ModelSource } from './source';

/** One list as on the device's own screen: built-in models first, then those to download. */
export function LibraryPanel(props: { data: ModelSnapshot; t: Labels; source: ModelSource }) {
  const [local, setLocal] = createSignal(false);
  const heading = createUniqueId();
  const visible = () => choices(props.data).filter(item => !local() || item.downloaded);
  const changed = () => props.data.pending_name !== props.data.effective_name;
  return (
    <section class="device-models__group" aria-labelledby={heading}>
      <strong id={heading}>{props.t.current} <span data-boot="current">{props.data.effective_name}</span>
        <Show when={changed()}> → {props.t.pending} <span data-boot="pending">{props.data.pending_name}</span></Show></strong>
      <Show when={props.data.failed}><p role="status" data-note="failed">{props.t.startFailed}</p></Show>
      <Show when={!props.data.failed && props.data.sunnypilot_missing}>
        <p role="status" data-note="missing">{props.t.missing}</p>
      </Show>
      <Show when={props.data.downloading}>
        <div class="device-models__group" role="status" data-note="downloading">
          <span>{props.t.progress} · {props.data.downloading_name}</span>
          <ProgressBar ariaLabel={props.t.progress} />
        </div>
      </Show>
      <p class="cw-supporting-text">{props.t.hint}</p>
      <Checkbox checked={local()} onChange={setLocal} label={props.t.local} />
      <ul class="system-list" aria-label={props.t.models}>
        <For each={visible()} keyed={item => item.id} fallback={<li class="system-row">{props.t.empty}</li>}>{item => {
          const selected = () => item().id === props.data.selected;
          return (
            <li data-model={item().id} data-selected={selected() ? 'true' : undefined}>
              <SystemRow title={item().name} detail={description(item(), props.data, props.t)}
                status={selected() ? props.t.selected : undefined}
                disabled={selected() || !props.source.canSelect() || props.source.busy()}
                onClick={() => props.source.ask(item())} />
            </li>
          );
        }}</For>
      </ul>
      <Show when={props.data.acknowledgment}>{notice => <>
        <p class="cw-supporting-text">{props.t.offline}</p>
        <small class="cw-supporting-text" data-notice>{notice()}</small>
      </>}</Show>
    </section>
  );
}
